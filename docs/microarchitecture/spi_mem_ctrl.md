# `spi_mem_ctrl.v` — SPI command layer + burst logic

Refinement of `docs/architecture.md` §5.1 (internal bus), §5.2 (the
command/burst/mapping bullets), §6.4 (`SPI_DIV`), and §8 (which splits the SPI
block into `spi_phy.v` = shift register + SCK divider and `spi_mem_ctrl.v` =
command layer + burst logic). This document is the implementation contract for
the module. It builds directly on the already-verified `spi_phy.v` (see
`docs/microarchitecture/spi_phy.md`).

## Role & placement

The command layer + burst logic of the SPI stack. It sits between the internal
bus (post-`bus_arbiter`) and `spi_phy.v`, which it **instantiates internally**.
It owns everything the PHY deliberately does not: command framing
(`03h` read / `02h` write), 24-bit address emission, chip-select ownership
(CS0_n / CS1_n), burst continuation, and deselect timing. Its boundary exposes
the *physical* SPI bus (`sck` / `mosi` / `miso` / `cs0_n` / `cs1_n`), so
`soc_top` only wires pins, and the §9.1 verification (a Python SPI slave model
driving MISO, observing MOSI/SCK/CS) tests the whole stack as one unit.

## Interface

```verilog
module spi_mem_ctrl #(
    parameter MEM_CONFIG = "FLASH_RAM"   // "FLASH_RAM" | "RAM_ONLY"
) (
    input  wire        clk,
    input  wire        rst_n,        // async active-low

    // Internal-bus slave (single outstanding, §5.1)
    input  wire        req_valid,
    output wire        req_ready,    // comb: high in IDLE and HOLD
    input  wire [31:0] req_addr,
    input  wire        req_we,       // 1 = store
    input  wire [1:0]  req_size,     // 00=byte, 01=half, 10=word
    input  wire [31:0] req_wdata,    // LSB-aligned
    output reg         rsp_valid,    // 1-cycle pulse: read data valid / write done
    output reg  [31:0] rsp_rdata,    // LSB-aligned (unused upper lanes = 0)

    input  wire        burst_abort,  // force CS deselect at word granularity (§5.2)
    input  wire [7:0]  spi_clk_div,  // SPI_DIV (§6.4); latched at CS assertion
    output wire        spi_active,   // any CS_n low -> dbg_spi_active (§7)

    // Physical SPI bus (spi_phy instantiated inside)
    output wire        sck,
    output wire        mosi,
    input  wire        miso,
    output reg         cs0_n,
    output reg         cs1_n
);
```

`req_ready` is combinational (high in `IDLE` and `HOLD`); `rsp_valid` /
`rsp_rdata` are registered.

### Internal-bus handshake (§5.1)

Single outstanding transaction. `req_ready` is high only in `IDLE` (ready to
begin a fresh frame) and `HOLD` (ready to continue/redirect after a completed
word); it is low during all active transfer phases. A request is *accepted* on
the cycle `req_valid && req_ready`. `rsp_valid` always eventually follows an
accepted request (one-cycle pulse); `rsp_rdata` is valid that cycle for reads.

## Address mapping & chip select (§5.2)

Derived combinationally from the accepted request:

- **SPI address** = `req_addr[23:0]`. `req_addr[29:24]` are ignored, so each
  region aliases every 16 MB (the cocotb model implements the same rule so RTL
  and model agree). An access with `req_addr[29:24] != 0` does **not** halt.
- **Chip select** from region bits `req_addr[31:30]`:
  - `MEM_CONFIG = "FLASH_RAM"`: code region `00` -> CS0 (flash),
    data region `01` -> CS1 (SRAM).
  - `MEM_CONFIG = "RAM_ONLY"`: any region -> CS0 (SRAM); CS1_n tied inactive
    (constant `1`, pin becomes spare).

### Contract with upstream decode

The controller only ever receives code/data-region accesses — peripheral and
reserved accesses are routed away before the caches/arbiter (§5.1), and
writes to the read-only code region (flash, `FLASH_RAM`) are halted upstream.
Consequences the controller relies on:

- A store always targets an SRAM chip select, so the controller issues `02h`
  unconditionally for `req_we` (no per-CS write legality check here).
- The controller never sees a peripheral/reserved address; it does not decode
  or halt on `req_addr[31:30] >= 2'b10`.

## FSM / datapath

A byte-serial engine drives the PHY one byte at a time (address MSB-first).

| State | Action |
|---|---|
| `IDLE` | CS_n all high, SCK/MOSI idle. `req_ready=1`. On accept: latch `div_frame = spi_clk_div`, drive the selected CS low, -> `CMD`. |
| `CMD` | send 1 command byte (`03h` read / `02h` write) -> `ADDR`. |
| `ADDR` | send `spi_addr[23:16]`, `[15:8]`, `[7:0]` (MSB-first) -> `DATA`. |
| `DATA` | `N = 1<<req_size` data bytes. **Read:** send `0x00` dummies, capture `rx_byte` into lane `rdata[8*i +: 8]`. **Write:** send `wdata[8*i +: 8]`. Byte `i` corresponds to SPI address `A+i`. -> `WORD_DONE`. |
| `WORD_DONE` | pulse `rsp_valid` (with `rsp_rdata` for reads); latch `last_{cs, we, spi_addr, size}` -> `HOLD`. |
| `HOLD` | CS stays low; `req_ready=1`. On the next accepted request decide continue vs. break (below). `burst_abort` -> `DESELECT`. |
| `DESELECT` | CS_n high; wait `2*eff_div` sysclk cycles (>= 1 SCK period, §5.2); SCK/MOSI idle -> `IDLE`. |

Each of `CMD` / `ADDR` / `DATA` pulses `phy.start` with the current byte and
advances on `phy.done`. Byte ordering is **little-endian**: SPI address `A`
holds the least-significant byte, so the first read byte lands in `rdata[7:0]`
and the first write byte sourced is `wdata[7:0]`. Unused upper `rdata` lanes on
a sub-word read are zero-filled (the LSU does sign/zero extension).

A word read/write is `1 (cmd) + 3 (addr) + 4 (data) = 8` bytes = 64 SPI clocks,
matching the §5.2 budget. Bytes stream with at most a 1-cycle inter-byte gap;
gaps are functionally harmless (static SPI — see the `spi_phy` note), and can be
driven to zero (issue `start` in the `done` cycle, when the PHY is already
`!busy`) as a later optimization if the exact budget is needed.

## Burst continuation (§5.2)

On a request accepted **in `HOLD`** (CS still low from the previous word),
continue *without* re-sending command+address iff **all** of:

```
  !burst_abort
  && req_we == last_we                          // same direction
  && req_cs == last_cs                          // same chip select
  && sum[23:0] == req_spi_addr && sum[24] == 0  // consecutive, no 24-bit wrap
        where sum = {1'b0, last_spi_addr} + last_size   // 25-bit add
```

A qualifying continuation jumps straight to `DATA` for the next word (CS held
low), costing 32 SPI clocks for a word instead of 64.

Two mapping subtleties from §5.2, both handled here:

- **`RAM_ONLY` SPI-address wrap** (`0xFFFFFC + 4 -> 0x000000`): the low 24 bits
  would spuriously match, so the 25-bit carry `sum[24]` is what breaks the
  burst. Continuing on the bus address there would silently transfer the wrong
  data.
- **`FLASH_RAM` region boundary** (`0x3FFF_FFFC -> 0x4000_0000`): breaks on the
  CS mismatch (CS0 -> CS1).

**Master identity** is enforced *externally*: the arbiter asserts `burst_abort`
on a master switch, and the prefetch unit asserts it on a redirect (§5.2), so
the controller needs only `(CS, direction, SPI address)` continuity plus
`burst_abort` — no master-ID port. Writes bursting only on the SRAM is
automatic (flash writes never reach the controller).

Any non-qualifying request, or `burst_abort` observed while in `HOLD`, routes
to `DESELECT` (raise CS, wait the deselect time), then the controller serves
the pending request as a fresh frame from `IDLE`. There is no HOLD timeout:
leaving CS low while idle-waiting is spec-tolerated (static SPI), and
`burst_abort` guarantees the other master is never blocked. Aborts take effect
at **word granularity** — an accepted request always finishes and delivers its
`rsp_valid` before CS_n rises (§5.1).

## Divisor & timing details

- `div_frame` is latched from `spi_clk_div` at CS assertion and fed to
  `phy.div` for the entire frame (including burst continuations, since CS stays
  low). This honors §6.4: a `SPI_DIV` write takes effect at the next CS
  assertion, never mid-transfer.
- The deselect width uses `phy.eff_div` (combinational, post `0->1` clamp):
  `2*eff_div` sysclk cycles = one SCK period.
- Reset / idle: CS_n all high, SCK/MOSI low (the PHY drives SCK/MOSI), FSM in
  `IDLE`.
- `spi_active = ~(cs0_n & cs1_n)` (drives `dbg_spi_active`, §7).

## Key decisions (and rejected alternatives)

1. **Controller instantiates `spi_phy`** rather than the two being siblings
   wired in `soc_top`. Makes the SPI pin bundle atomic and matches the §9.1
   full-stack verification (slave model on MISO, observing MOSI/SCK/CS).
   *Rejected:* sibling modules in `soc_top` — spreads the physical SPI bus
   across two instances and duplicates wiring for no benefit.
2. **CS mapping lives in the controller**, derived from `req_addr[31:30]` +
   `MEM_CONFIG`, rather than a pre-decoded `cs_sel` input. Keeps the
   `(CS, SPI address)` continuation check self-contained with the exact data it
   tests — the whole point of §5.2's mapping subtlety.
   *Rejected:* a `cs_sel` port from `soc_top` — splits the continuation
   invariant across two modules.
3. **`burst_abort` instead of a master-ID port** for the "same master" rule.
   The arbiter already must abort on a master switch; a master-ID comparator
   here would be redundant state that can disagree with the arbiter.
   *Rejected:* threading a master-ID through the bus and comparing it here.
4. **No HOLD timeout.** Static SPI tolerates CS-low idle indefinitely, and
   `burst_abort` frees the bus when another master needs it.
   *Rejected:* a fixed-cycle HOLD timeout — adds a tunable with no correctness
   or meaningful performance value in v1.

## Verification note

Unit-tested (§9.1) against a Python SPI SRAM/flash slave model driving MISO:
command bytes (`03h`/`02h`) and 24-bit address, read *and* write burst
continuation, direction-change burst breaks, burst breaks at the `FLASH_RAM`
region boundary and the `RAM_ONLY` SPI-address wrap despite consecutive bus
addresses (continuation keyed on `(CS, SPI address)`), the 16 MB
address-aliasing rule (`addr[29:24]` ignored), and CS deselect timing. Full
plan in `docs/verification/spi_mem_ctrl.md`.
