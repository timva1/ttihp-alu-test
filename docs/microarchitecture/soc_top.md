# `soc_top.v` — SoC integration: parameters, bus wiring, address decode

Refines `docs/architecture.md` §1 (block diagram), §3 (parameters), §5.1
(internal bus + address decode), §6 (peripheral bus), §7 (status/debug pins,
reset synchronizer), §8 (file plan).

## Role & placement

`soc_top` is everything inside the TinyTapeout wrapper except pin mapping. The
wrapper (`project.v`, `tt_um_timva1_rv32e`) instantiates exactly one `soc_top`
with the tape-out parameter set and maps its boundary to TT pins (§7).

This module is **pure structure** — parameters, sub-block instances, the address
demux/response mux, the `SYS_ID` parameter encoding, the reset synchronizer, and
the debug taps. It holds **no datapath and no FSM**; the only sequential state it
owns is the 2-flop reset synchronizer and the one-bit `dbg_retire` heartbeat flop
(§7).

Note the implementation grouping differs from the §1 logical diagram: `cpu_core`
contains only decoder/alu/rf/lsu (`cpu_core.v` header); the two FIFO decouplers
**`prefetch` and `lsq` are instantiated here in `soc_top`**, not inside the core.

```
        clk,rst_n                                                  SPI pins
           │                                                    sck/mosi/miso
   ┌───────┼──────────────────────── soc_top ──────────────────── cs0_n/cs1_n ──┐
   │  reset sync → rst_n_sync (to all)                                 ▲          │
   │                                                                   │          │
   │  cpu_core ─instr─ prefetch ─ icache ──┐                     spi_mem_ctrl     │
   │     │  ▲                               ├── bus_arbiter ─────────┘ (spi_phy    │
   │     │  └lsq_empty            memory    │   (i_ wins? no: d_ wins)   inside)    │
   │     │data(enq)                path     │                                      │
   │     ▼                    ┌── dcache ───┘                                      │
   │    lsq ─d_req─ DEMUX ────┤ addr[31:30]                                        │
   │                          └── periph_regs ─┬─ uart ── uart_tx / uart_rx        │
   │                            (spi_div)      └─ i2c_master ─ scl/sda oe,i        │
   │  status: halted + 6× dbg_*                                                    │
   └──────────────────────────────────────────────────────────────────────────────┘
```

## Interface (soc_top boundary)

### Parameters (all of §3; defaults per the §3 table)
`CORE_ARCH, OPT_GOAL, ENABLE_SUBWORD, PREFETCH_DEPTH, MEM_CONFIG, RESET_PC,
SPI_CLK_DIV_RST, UART_DIV_RST, LSQ_DEPTH, LSQ_FORWARD, ICACHE_SIZE, DCACHE_SIZE,
DCACHE_WRITE_POLICY, CACHE_WAYS, CACHE_BLOCK, ICACHE_MEM_TECH, DCACHE_MEM_TECH.`
`RV32E` is fixed to 1 (v1 base). I2C's divisor reset is not a §3 parameter, so
`i2c_master` keeps its own `DIV_RST` default.

### Pins
| Group | Ports | Dir |
|---|---|---|
| Clock/reset | `clk`, `rst_n` (async active-low) | in |
| SPI | `sck`, `mosi`, `cs0_n`, `cs1_n` | out |
| SPI | `miso` | in |
| UART | `uart_tx` | out |
| UART | `uart_rx` | in |
| I2C | `scl_i`, `sda_i` (sampled lines) | in |
| I2C | `scl_oe`, `sda_oe` (open-drain: 1 = pull low) | out |
| Status | `halted` | out |
| Debug | `dbg_fetch_stall`, `dbg_mem_stall`, `dbg_lsq_busy`, `dbg_retire`, `dbg_rx_valid`, `dbg_spi_active` | out |

Spare `ui_in` GPIO stays in `project.v`'s `_unused` (§6.3 defers GPIO to a
later revision).

## Internal structure

### Reset synchronizer (§7)
A 2-flop synchronizer clocked by `clk`, reset asynchronously by `rst_n`
(async assert, synchronous deassert). It produces `rst_n_sync`, which feeds the
`rst_n` input of **every** submodule. `project.v` passes the raw async `rst_n`
straight in.

### Instruction path (always memory-region)
The prefetch unit holds at the `0x8000_0000` boundary and never speculatively
touches the peripheral/reserved regions (§4.4), so the instruction port needs
**no address decode** — every fetch is code/data-region and flows straight to
the arbiter:
```
cpu_core.instr_side ── prefetch ──(req/rsp, abort)── icache ──(i_*)── bus_arbiter.i_
```
`cpu_core.halt` drives `prefetch.halt`.

### Data path (peripheral demux)
The LSQ presents both memory and peripheral accesses on one `d_req_*` master
port; it is region-aware only to suppress forwarding and to gate `d_abort`
(`lsq.v`). `soc_top` performs the routing:

- `is_periph = (d_req_addr[31:30] == 2'b10)`. The reserved region (`2'b11`)
  never appears here — the LSU halts it before enqueue (`lsu.v`) — so `2'b10`
  is the only `addr[31]==1` case that reaches the data master.
- **Request demux:**
  `dcache.req_valid   = d_req_valid & ~is_periph`,
  `periph_regs.req_valid = d_req_valid &  is_periph`.
  `lsq.d_req_ready = is_periph ? periph_req_ready : dcache_req_ready`.
- **Response merge** (single-outstanding ⇒ at most one path live, at most one
  `rsp_valid` pulse): `d_rsp_valid = periph_rsp_valid | dcache_rsp_valid`,
  `d_rsp_rdata = periph_rsp_valid ? periph_rsp_rdata : dcache_rsp_rdata`.
- `lsq.d_abort` (already memory-region-only) → `dcache.abort`.
- `lsq.d_req_atomic` (tied 0) is unused — the arbiter's atomic-lock input comes
  from `dcache.d_req_atomic` / `icache.i_req_atomic`, not from the LSQ; it is
  collected into `_unused`.

Memory data then flows `dcache ──(d_*)── bus_arbiter.d_`, and both masters share
`bus_arbiter ──(req/rsp, burst_abort)── spi_mem_ctrl` (which instantiates
`spi_phy` internally and exposes the physical SPI bus).

### Peripheral subsystem
`periph_regs` is the peripheral-bus slave. It broadcasts the register strobe bus
(`periph_addr[3:0]`, `periph_we`, `periph_wdata`, plus `uart_access` /
`i2c_access` selects) to `uart` and `i2c_master`, collects their combinational
`uart_rdata` / `i2c_rdata`, and emits `spi_div` → `spi_mem_ctrl.spi_clk_div`.
UART serial lines (`uart_tx`/`uart_rx`) and I2C open-drain lines
(`scl_i/sda_i/scl_oe/sda_oe`) reach the boundary.

### Control / status wiring
- `cpu_core.halt`  → `prefetch.halt`, `lsq.halt`.
- `lsq.drained`    → `cpu_core.lsq_empty` (the §2.2 halt gate).
- `cpu_core.halted`→ `halted` pin.

## `SYS_ID` parameter encoding

`soc_top` maps its parameters to the pre-encoded fingerprint parameters of
`periph_regs` (which lays them into `SYS_ID[23:0]`, §6):

| periph_regs param | soc_top expression |
|---|---|
| `CORE_ARCH_PIPE` | `CORE_ARCH == "PIPELINED"` |
| `ENABLE_SUBWORD` | `ENABLE_SUBWORD` |
| `MEM_CONFIG_FLASHRAM` | `MEM_CONFIG == "FLASH_RAM"` |
| `LSQ_FORWARD` | `LSQ_FORWARD` |
| `DCACHE_WRITEALLOC` | `DCACHE_WRITE_POLICY == "WRITEALLOCATE"` |
| `CACHE_2WAY` | `CACHE_WAYS == 2` |
| `CACHE_BLOCK8` | `CACHE_BLOCK == 8` |
| `PREFETCH_DEPTH_ENC` | `0/2/4/8 → 0..3` |
| `LSQ_DEPTH_ENC` | `0/2/4/8 → 0..3` |
| `ICACHE_SIZE_ENC` | `0/32/64/128/256 → 0..4` |
| `DCACHE_SIZE_ENC` | same |
| `ICACHE_MEM_TECH_ENC` | `ICACHE_MEM_TECH` (0..7) |
| `DCACHE_MEM_TECH_ENC` | `DCACHE_MEM_TECH` (0..7) |

The 0/2/4/8 and size encodings are computed with `localparam` conditional
chains.

## Debug taps (§7)

Sourced so `soc_top` stays pure-wiring where possible. `cpu_core` gains two
additive observability outputs (`retire`, `fetch_stall` — pure taps, no behavior
change) so the two core-related debug pins are exact rather than approximated:

| Pin | Source |
|---|---|
| `dbg_fetch_stall` | `cpu_core.fetch_stall` = `state==FETCH && !instr_valid` |
| `dbg_mem_stall` | `lsq.load_pending` |
| `dbg_lsq_busy` | `lsq.lsq_busy` |
| `dbg_retire` | flop toggled on each `cpu_core.retire` pulse (`state==WB`, one pulse/instruction) |
| `dbg_rx_valid` | `uart.rx_valid_o` |
| `dbg_spi_active` | `spi_mem_ctrl.spi_active` |

## Timing

Wholly combinational except the reset synchronizer and the `dbg_retire` flop.
The demux/merge logic is combinational and adds no latency to the internal-bus
protocol (§5.1): it only steers `req_valid`/`req_ready` and selects the
`rsp_valid`/`rsp_rdata` source. Every submodule shares the single `clk` domain;
SPI SCK and I2C SCL are divided *enables* generated inside their blocks — no CDC.

## Key decisions & rejected alternatives

- **Peripheral routing in `soc_top`, not in the LSQ.** The LSQ owns ordering and
  forwarding and is only *region-aware*; making it also drive two physical
  slaves would fold bus-fabric structure into a datapath block. Keeping the
  demux here leaves the LSQ with one clean master port and puts all address
  decode in the integration layer (§5.1).
- **No decode on the instruction port.** Justified by §4.4 (prefetch never
  leaves the memory regions), so the I-side is a straight prefetch→I$→arbiter
  chain — no periph mux, no wasted logic.
- **Reset synchronizer in `soc_top`** (not `project.v`): one synchronized reset
  serves the whole SoC from a single place; the wrapper stays pin-mapping only.
- **Real `cpu_core` taps for `dbg_retire`/`dbg_fetch_stall`** (rather than
  proxying from `instr_ready`/`instr_valid` at the top level): the pins then
  carry the exact §7 semantics, at the cost of two purely-additive outputs on
  the (verified) core. `dbg_retire` is one pulse per instruction that reaches
  writeback — halting instructions never retire, matching intent.
- **`i2c_master` divisor left at its module default:** §3 defines no I2C divisor
  reset parameter, so `soc_top` does not invent one; software sets `I2C_DIV` at
  runtime (§6.2).
```
