# `periph_regs.v` — peripheral register decode / bus response

Refinement of `docs/architecture.md` §6 (the peripheral register map, base
`0x8000_0000`), §5.1 (the internal single-outstanding bus), §6.4 (`SPI_DIV`
runtime knob), and §8 (which lists `periph_regs.v` = "register decode, SPI_DIV,
SYS_ID"). This document is the implementation contract for `periph_regs.v`. It
also **defines the `periph_regs.v` ↔ bus and `periph_regs.v` ↔ peripheral
boundaries**: it consumes the internal-bus slave protocol on one side and drives
the single-cycle register-access strobe that `uart.md` / `i2c_master.md` already
defined on the other.

## Role

The **one slave on the peripheral bus** (data port only, region
`0x8000_0000`–`0xBFFF_FFFF`, already selected by `soc_top`'s `req_addr[31:30]`
region decode; MMIO is uncacheable and never store→load forwarded, §5.1). It:

- does the **coarse "which peripheral" decode** on `req_addr[7:4]` and forwards
  the common single-cycle register-access strobe (`access` + `addr[3:0]` + `we`
  + `wdata`) to `uart.v` and `i2c_master.v` — fine decode among a peripheral's
  own registers stays *inside* that peripheral, as those modules already do;
- **owns the two leaf registers directly**: `SPI_DIV` (`0x20`) and `SYS_ID`
  (`0x24`) — the ones §8 assigns to this file, with no separate datapath block;
- **muxes read data** from the selected peripheral or leaf register;
- **forms the bus response** (`req_ready`, `rsp_valid`, `rsp_rdata`) — it is the
  only peripheral-bus slave, so soc_top stays a pure router.

This continues the house split: the peripherals own their own datapath and
policy; `periph_regs.v` owns only the address map and the bus handshake.

## Interface

```verilog
module periph_regs #(
    // SPI_DIV reset value (§6.4 / §3)
    parameter [7:0]  SPI_CLK_DIV_RST = 8'd4,
    // SYS_ID version field (bits[31:24])
    parameter [7:0]  SYS_VERSION     = 8'd1,
    // fingerprint sources (plumbed from soc_top; encoded into SYS_ID[23:0])
    parameter        CORE_ARCH_PIPE      = 1'b0,  // 0=MULTICYCLE, 1=PIPELINED
    parameter        ENABLE_SUBWORD      = 1'b1,
    parameter        MEM_CONFIG_FLASHRAM = 1'b1,  // 0=RAM_ONLY, 1=FLASH_RAM
    parameter        LSQ_FORWARD         = 1'b1,
    parameter        DCACHE_WRITEALLOC   = 1'b0,  // 0=WRITETHROUGH, 1=WRITEALLOCATE
    parameter        CACHE_2WAY          = 1'b0,  // 0=1-way, 1=2-way
    parameter        CACHE_BLOCK8        = 1'b0,  // 0=4B, 1=8B
    parameter [1:0]  PREFETCH_DEPTH_ENC  = 2'd1,  // 0/2/4/8 -> 0..3
    parameter [1:0]  LSQ_DEPTH_ENC       = 2'd1,  // 0/2/4/8 -> 0..3
    parameter [2:0]  ICACHE_SIZE_ENC     = 3'd0,  // 0/32/64/128/256 -> 0..4
    parameter [2:0]  DCACHE_SIZE_ENC     = 3'd0,  // 0/32/64/128/256 -> 0..4
    parameter [2:0]  ICACHE_MEM_TECH_ENC = 3'd0,  // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
    parameter [2:0]  DCACHE_MEM_TECH_ENC = 3'd0   // same encoding
) (
    input  wire        clk,
    input  wire        rst_n,            // async active-low

    // ---- peripheral-bus slave (internal-bus protocol, §5.1) --------------
    input  wire        req_valid,        // request present (region already peripheral)
    input  wire        req_we,           // 1 = store
    input  wire [7:0]  req_addr,         // req_addr[7:0] — offset within the peripheral region
    input  wire [1:0]  req_size,         // accepted, unused (word-only map)
    input  wire [31:0] req_wdata,        // store data, LSB-aligned
    output wire        req_ready,        // constant 1 — registers never stall
    output reg         rsp_valid,        // 1-cycle pulse: read data valid / write complete
    output reg  [31:0] rsp_rdata,        // load data

    // ---- register-access strobe to the sub-peripherals -------------------
    // addr/we/wdata are broadcast to both; only the matching *_access pulses.
    output wire [3:0]  periph_addr,      // = req_addr[3:0]
    output wire        periph_we,
    output wire [31:0] periph_wdata,
    output wire        uart_access,      // strobe: this cycle's access hits the UART window
    output wire        i2c_access,       // strobe: this cycle's access hits the I2C window
    input  wire [31:0] uart_rdata,       // combinational read data from uart.v  (pre-edge)
    input  wire [31:0] i2c_rdata,        // combinational read data from i2c_master.v (pre-edge)

    // ---- to spi_mem_ctrl -------------------------------------------------
    output wire [7:0]  spi_div           // current SPI_DIV (0-clamped), sampled at CS by spi_mem_ctrl
);
```

### The `periph_regs.v` ↔ bus boundary (defined here)

| Signal | Meaning |
|---|---|
| `req_valid` | A peripheral-region request is presented. `soc_top` has already decided the region (`req_addr[31:30]`); `periph_regs` only sees peripheral traffic, so `req_addr[7:0]` (the offset) is sufficient. |
| `req_ready` | Constant `1`. Registers never stall, so every request is accepted the cycle it appears — single-outstanding is trivially honored. |
| `rsp_valid` | Registered 1-cycle pulse, exactly one cycle after acceptance, for **both** reads and writes ("write complete"). Guarantees §5.1's "every accepted request gets a response". |
| `rsp_rdata` | Registered snapshot of the combinational read mux taken at the accepted edge. |

### The `periph_regs.v` ↔ peripheral boundary (matches `uart.md`/`i2c_master.md`)

`uart.v` and `i2c_master.v` already expose an identical strobe port: `access`,
`addr[3:0]`, `we`, `wdata[31:0]`, combinational `rdata[31:0]`. `periph_regs`
drives `periph_addr`/`periph_we`/`periph_wdata` to **both** peripherals in
parallel and pulses only the selected `*_access`. Because every read side-effect
in those modules (pop RX, clear sticky status, launch a command) is gated by
`access`, the non-selected peripheral safely ignores the broadcast payload.

## Registers & internal state

| Reg | Offset | State here | Reset | Notes |
|---|---|---|---|---|
| `SPI_DIV` | `0x20` | `spi_div_r[7:0]` | `SPI_CLK_DIV_RST` | Write clamps 0→1 **on write** (§6.4), so stored & read-back value is never 0. |
| `SYS_ID` | `0x24` | none (constant wire) | — | Read-only; writes ignored. Built from parameters (below). |

Everything else (`UART_*`, `I2C_*`) is state inside the sub-peripherals; this
module holds no copy of it.

### SYS_ID encoding (bits[31:0], lossless — refines §6)

```
[31:24] SYS_VERSION
[   23] reserved (read 0)
[22:20] DCACHE_MEM_TECH_ENC (0..7; 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA, §5.4)
[19:17] ICACHE_MEM_TECH_ENC (0..7; same encoding)
[16:14] DCACHE_SIZE_ENC   (0/32/64/128/256 -> 0..4)
[13:11] ICACHE_SIZE_ENC   (0/32/64/128/256 -> 0..4)
[10: 9] LSQ_DEPTH_ENC     (0/2/4/8 -> 0..3)
[ 8: 7] PREFETCH_DEPTH_ENC(0/2/4/8 -> 0..3)
[    6] CACHE_BLOCK8       (0=4B, 1=8B)
[    5] CACHE_2WAY         (0=1-way, 1=2-way)
[    4] DCACHE_WRITEALLOC  (0=WRITETHROUGH, 1=WRITEALLOCATE)
[    3] LSQ_FORWARD
[    2] MEM_CONFIG_FLASHRAM (0=RAM_ONLY, 1=FLASH_RAM)
[    1] ENABLE_SUBWORD
[    0] CORE_ARCH_PIPE      (0=MULTICYCLE, 1=PIPELINED)
```

`soc_top` is responsible for translating the human-facing parameters
(`PREFETCH_DEPTH=4`, `ICACHE_SIZE=128`, `CORE_ARCH="PIPELINED"`, …) into these
encoded parameter inputs; `periph_regs` just concatenates them. Keeping the
translation in `soc_top` avoids string-compare / value-decode logic inside this
small module and keeps the fingerprint a pure wire.

## Behavior (coarse decode on `req_addr[7:4]`)

| `req_addr[7:4]` | Region | On read (`rdata` mux, pre-edge) | On write |
|---|---|---|---|
| `0x0` | UART (`0x00`–`0x0F`) | `uart_rdata` | pulse `uart_access` |
| `0x1` | I2C (`0x10`–`0x1F`) | `i2c_rdata` | pulse `i2c_access` |
| `0x2`, `addr[3:0]=0x0` | `SPI_DIV` (`0x20`) | `{24'b0, spi_div_r}` | update `spi_div_r` (0-clamped) |
| `0x2`, `addr[3:0]=0x4` | `SYS_ID` (`0x24`) | the constant above | ignored |
| anything else | undefined | `32'b0` | ignored (no halt, §6) |

- `accepted = req_valid & req_ready` (= `req_valid`, since `req_ready≡1`).
- `uart_access = accepted & (req_addr[7:4]==0x0)`,
  `i2c_access  = accepted & (req_addr[7:4]==0x1)`.
- `SPI_DIV` write: `if (accepted & req_we & sel_spidiv) spi_div_r <= (req_wdata[7:0]==8'd0) ? 8'd1 : req_wdata[7:0];`
- Undefined offset still produces a `rsp_valid` pulse (read returns 0, write is
  a no-op) so the LSQ is never left waiting.

## Timing

- `req_ready` — combinational constant 1.
- Read data mux (`uart_rdata`/`i2c_rdata`/`SPI_DIV`/`SYS_ID`/0) is **combinational
  from pre-edge state**, exactly the state `uart.v`/`i2c_master.v` present. At the
  accepted edge it is registered into `rsp_rdata` while the peripheral's own read
  side-effects fire at that same edge — so the captured value is the correct
  pre-side-effect snapshot (matches `uart.md`'s "`periph_regs` registers `rdata`
  into `rsp_rdata` … read side-effects fire at the next edge").
- `rsp_valid` — registered, high for exactly one cycle, one cycle after
  acceptance, for reads and writes alike. **1-cycle access latency.**
- `spi_div` — combinational from `spi_div_r`; its "takes effect at next CS"
  semantics (§6.4) live in `spi_mem_ctrl`, which samples it at CS assertion, not
  here.

## Key decisions (and rejected alternatives)

1. **`periph_regs` owns the bus response, not `soc_top`.** It is the only
   peripheral-bus slave and already holds the read mux, so forming
   `rsp_valid`/`rsp_rdata` here keeps `soc_top` a pure region router.
   *Rejected:* timing the response in `soc_top` — duplicates the offset decode.
2. **Coarse-only decode; leaf decode stays in each peripheral.** Matches the
   already-built strobe contract of `uart.v`/`i2c_master.v` (they decode
   `addr[3:0]` and gate their own side-effects). *Rejected:* flattening all
   register decode into `periph_regs` — would re-implement side-effect gating and
   fight the existing port.
3. **Clamp `SPI_DIV` 0→1 on write** (stored value never 0), so read-back agrees
   with the divisor `spi_mem_ctrl` actually uses. *Rejected:* clamp only on the
   `spi_div` output — read-back of 0 would disagree with the effective divisor.
4. **Undefined offset: `rdata=0`, no strobe, but still respond.** Per §6 ("reads
   return 0, writes ignored, no halt"); the response pulse keeps the bus
   invariant. *Rejected:* halting or withholding `rsp_valid` — both violate §6/§5.1.
5. **Fingerprint spills into former-reserved bits [23:17]; `soc_top` pre-encodes
   the parameters.** Makes `SYS_ID` lossless (agreed change to §6) while keeping
   this module a pure concatenation with no string/value decode. *Rejected:* a
   lossy 16-bit packing (would hide the D$ size); *rejected:* decoding
   string/size parameters inside `periph_regs` (belongs in `soc_top`).

## Verification note

Unit-tested by driving the bus slave port directly with mock `uart_rdata` /
`i2c_rdata` inputs (the real peripherals are verified separately): check the
coarse decode → strobe routing, the read mux + 1-cycle `rsp_valid` for every
region including undefined offsets, `SPI_DIV` reset / write / 0-clamp / read-back,
and `SYS_ID` = the exact encoding for a couple of parameter sets. Detailed plan
in `docs/verification/periph_regs.md`.
