# `bus_arbiter.v` — 2:1 fixed-priority SPI bus arbiter

Refinement of `docs/architecture.md` §5.1 (internal bus + arbiter paragraph),
§5.4 (atomic cache fills), and §8 (file `bus/bus_arbiter.v`). This document is
the implementation contract for the module. It builds directly on the
already-verified `spi_mem_ctrl.v` (see `docs/microarchitecture/spi_mem_ctrl.md`),
whose slave interface the arbiter drives.

## Role & placement

The single point where the two SPI-bound masters contend for the one
`spi_mem_ctrl` slave:

- **Instruction** master — the prefetch unit, backed by the I$ (§4.4, §5.4).
- **Data** master — the load/store queue, backed by the D$ (§4.5, §5.4).

Fixed priority, **data wins** (loads/stores are on the program's critical path;
prefetch is speculative and can re-burst, §5.1). A cache *hit* is satisfied
inside the I$/D$ and never reaches the arbiter; peripheral and reserved
accesses are routed away by address decode *before* the caches (§5.1), so the
arbiter sees **only** code/data-region SPI accesses. It therefore does **no
region decode** and is `MEM_CONFIG`-agnostic (parameterless).

Placement in the pipeline (§5.4):
`core → prefetch/LSQ → addr decode → [cache] → bus_arbiter → spi_mem_ctrl → SPI`.
When caches are off (`*CACHE_SIZE = 0`, the default) they are pure pass-throughs,
so the arbiter's two masters are then the prefetch unit and the LSQ directly;
either way both speak the §5.1 internal-bus protocol.

`spi_clk_div`, `spi_active`, and the physical SPI pins bypass the arbiter — the
top level wires them straight to `spi_mem_ctrl`. The arbiter handles only the
request/response channel plus `burst_abort`.

## Interface

```verilog
module bus_arbiter (
    input  wire        clk,
    input  wire        rst_n,        // async active-low

    // ---- Instruction master (from prefetch / I$) — §5.1 internal bus ----
    input  wire        i_req_valid,
    output wire        i_req_ready,
    input  wire [31:0] i_req_addr,
    input  wire        i_req_we,     // tied 0 upstream (I-side is read-only)
    input  wire [1:0]  i_req_size,
    input  wire [31:0] i_req_wdata,
    output wire        i_rsp_valid,
    output wire [31:0] i_rsp_rdata,
    input  wire        i_req_atomic, // 1 = non-final beat of an atomic fill group
    input  wire        i_abort,      // tear down my held burst (redirect / halt)

    // ---- Data master (from LSQ / D$) — §5.1 internal bus ----
    input  wire        d_req_valid,
    output wire        d_req_ready,
    input  wire [31:0] d_req_addr,
    input  wire        d_req_we,
    input  wire [1:0]  d_req_size,
    input  wire [31:0] d_req_wdata,
    output wire        d_rsp_valid,
    output wire [31:0] d_rsp_rdata,
    input  wire        d_req_atomic, // 1 = non-final beat of an atomic fill group
    input  wire        d_abort,

    // ---- Downstream master port to spi_mem_ctrl (§5.1 slave) ----
    output wire        req_valid,
    input  wire        req_ready,
    output wire [31:0] req_addr,
    output wire        req_we,
    output wire [1:0]  req_size,
    output wire [31:0] req_wdata,
    input  wire        rsp_valid,
    input  wire [31:0] rsp_rdata,
    output wire        burst_abort
);
```

The two master ports are the full §5.1 internal-bus slave signature; the
downstream port is the §5.1 master signature that `spi_mem_ctrl` exposes.
`i_req_we` is present for symmetry (a clean generic 2:1 mux) but is tied 0
upstream because the instruction side never writes.

## Internal structure — tiny grant FSM + combinational mux

The bus is **single-outstanding** (§5.1): at most one accepted request is in
flight at a time. The arbiter therefore only ever re-decides the owner *between*
an accepted request's `rsp` and the next accept — so §5.1's word-granularity
preemption ("the in-flight fetch word always completes and its `rsp_valid` is
delivered") falls out automatically rather than needing a dedicated abort path.

State (registered):

| Reg | Meaning |
|---|---|
| `granted` | current owner (`INSTR` / `DATA`) of the in-flight or just-completed request |
| `busy` | a request has been accepted and is awaiting its `rsp_valid` |
| `locked` | the last accepted beat asserted `*_req_atomic` — grant is pinned to `granted` |

Combinational owner select for this cycle:

```
if      (busy)   sel = granted;                       // can't switch mid-transaction
else if (locked) sel = granted;                       // pinned across an atomic fill
else if (d_req_valid) sel = DATA;                     // fixed priority: data wins
else if (i_req_valid) sel = INSTR;
else                  sel = DATA;                      // idle default (harmless)
```

Request forwarding (combinational, muxed by `sel`):

```
req_valid = (sel==DATA) ? d_req_valid : i_req_valid;
req_addr/req_we/req_size/req_wdata = mux(sel, d_*, i_*);
i_req_ready = req_ready & (sel==INSTR);
d_req_ready = req_ready & (sel==DATA);
```

Response routing (combinational): `rsp_valid` always follows the owner's
accepted beat, so it is steered to `granted`; `rsp_rdata` is broadcast (only the
side whose `*_rsp_valid` is high consumes it):

```
i_rsp_valid = rsp_valid & (granted==INSTR);   i_rsp_rdata = rsp_rdata;
d_rsp_valid = rsp_valid & (granted==DATA);    d_rsp_rdata = rsp_rdata;
```

Registered updates:

```
on accept (req_valid & req_ready):
    busy    <= 1;
    granted <= sel;
    locked  <= (sel==DATA) ? d_req_atomic : i_req_atomic;   // pin if not final beat
on rsp_valid:
    busy    <= 0;                                           // locked persists
reset: busy=0, locked=0, granted=INSTR (don't-care until first accept)
```

## `burst_abort` generation

```
burst_abort = (granted==INSTR) ? i_abort : d_abort;
```

The owner's own tear-down, masked by grant so the idle master cannot disturb the
active burst. **Handover between masters needs no extra abort:** when the winning
master presents its (discontinuous) request, `spi_mem_ctrl` self-breaks the
previous held burst — its `can_continue` check fails on the `(we, CS, SPI addr)`
mismatch, dropping `req_ready` in `S_HOLD`, and its `S_HOLD` branch
(`burst_abort || req_valid`) deselects. The case that genuinely *needs*
`i_abort`/`d_abort` is a master going **idle with CS still held low** (e.g. the
core halts and issues no follow-up request); without the explicit abort the slave
would park in `S_HOLD` holding CS_n low forever (`spi_active` stuck high).

## The `*_req_atomic` lock — why it exists

§5.4 promises cache fills are **atomic** ("a line is always either entirely valid
or entirely absent — no partial-line state exists and lines need no per-word
valid bits"). With `CACHE_BLOCK = 8` a fill is two §5.1 bus requests; a data
request arriving between them must not preempt the instruction-side fill (data
has priority, so absent the lock it would). The master asserts `*_req_atomic` on
every fill beat **except the last**; the arbiter's `locked` bit keeps `granted`
pinned across the group, and the higher-priority data master waits until the
final (`atomic = 0`) beat's `rsp`. At the default `CACHE_BLOCK = 4` (one-word
fill) or with caches off, `*_req_atomic` is always 0 and this logic is inert.

Contract note: a locking master must complete its atomic group back-to-back. If
it asserted `atomic` and then never returned, the arbiter would park on it — this
is a well-behaved-master assumption, consistent with how the caches issue fills.

## Timing

Purely combinational request/response forwarding; the only sequential state is
the 3-bit grant FSM, updated at request/response boundaries. A request the
arbiter grants reaches `spi_mem_ctrl` in the same cycle and `req_ready` returns
combinationally — **zero added latency** on the granted path. No new clock
domains; single `clk`, async active-low `rst_n` (repo convention).

## Key decisions & rejected alternatives

1. **Owner re-decided only when not `busy`** (vs. mid-transaction preemption):
   single-outstanding makes this free and *is* §5.1's word-granularity guarantee
   — the accepted word always finishes and delivers its response.
2. **Per-master `*_req_atomic` lock** (vs. no lock, letting the I$ track per-word
   validity and re-burst word 1 after a preemption): rejected because it would
   violate §5.4's "no partial-line state / no per-word valid bits" contract and
   downgrade the continuation word from 32→64 SPI clocks on every split fill.
3. **Handover relies on the slave's self-break** (vs. the arbiter always pulsing
   `burst_abort` on every owner switch): rejected the always-pulse as redundant
   — `spi_mem_ctrl`'s `can_continue` already tears down a mismatched stream;
   `i_abort`/`d_abort` are reserved for the idle/halt case that actually needs
   an explicit tear-down.
4. **Per-master `i_abort`/`d_abort`, masked by grant** (vs. one shared abort pin):
   matches §5.2's named abort sources (prefetch redirect, arbiter preemption,
   halt) and keeps ownership qualification inside the arbiter instead of pushing
   it onto the top-level wiring.
