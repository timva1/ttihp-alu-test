# `prefetch.v` — sequential prefetch unit (fetch PC + FIFO + burst sequencing)

Refinement of `docs/architecture.md` §4.4 (prefetch unit), cross-referencing
§4.1 (core-facing role: sole owner of the instruction bus port), §5.1 (internal
bus protocol), §5.2 (SPI burst continuation), §5.3 (`RESET_PC`), and §8 (file
`core/prefetch.v`). This document is the implementation contract for the module.
It builds on the already-verified `bus_arbiter.v`
(`docs/microarchitecture/bus_arbiter.md`), whose instruction (`i_*`) port the
prefetch unit drives.

## Role & placement

Sole owner of the instruction bus port (§4.1). Sits between the core's fetch
stage and the instruction-side §5.1 bus:

`core ⟷ prefetch ─ [I$] ─ bus_arbiter (i_*) ─ spi_mem_ctrl ─ SPI`

In the baseline (`ICACHE_SIZE = 0`, the default) it connects straight to the
arbiter's instruction port; with an I$ present it connects through it. Either
way its downstream port speaks the §5.1 internal-bus master protocol.

It turns the core's "give me the next instruction" into sequential word reads,
relying on `spi_mem_ctrl`'s automatic burst continuation (§5.2 — consecutive
`(we, CS, SPI address)` reads from the same master skip command+address and cost
32 SPI clocks instead of 64) to amortize overhead, and hides fetch latency
behind execution via a small FIFO.

## Parameters

| Param | Values | Default | Meaning |
|---|---|---|---|
| `PREFETCH_DEPTH` | 0, 2, 4, 8 | 2 | FIFO capacity in words; `0` ⇒ a single staging register |
| `RESET_PC` | 32-bit | `0` | Reset fetch vector (§5.3) |

Internally `CAP = (PREFETCH_DEPTH==0) ? 1 : PREFETCH_DEPTH` is the FIFO capacity.

## Interface

```verilog
module prefetch #(
    parameter integer PREFETCH_DEPTH = 2,
    parameter [31:0]  RESET_PC       = 32'h0000_0000
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Core-facing (§4.4) ----
    output wire        instr_valid,    // FIFO non-empty: a word is available
    output wire [31:0] instr,          // head word
    output wire [31:0] instr_pc,       // head word's PC
    input  wire        instr_ready,    // core pops the head this cycle

    // ---- Redirect (taken branch / JAL / JALR) and halt ----
    input  wire        redirect_valid,
    input  wire [31:0] redirect_pc,
    input  wire        halt,

    // ---- Downstream §5.1 internal-bus master (to I$ / arbiter i_* port) ----
    output wire        req_valid,
    input  wire        req_ready,
    output wire [31:0] req_addr,
    output wire        req_we,         // tied 0 (instruction side is read-only)
    output wire [1:0]  req_size,       // tied 2'b10 (word)
    output wire [31:0] req_wdata,      // tied 0
    input  wire        rsp_valid,
    input  wire [31:0] rsp_rdata,
    output wire        abort           // -> arbiter i_abort (burst tear-down)
);
```

`req_we`/`req_size`/`req_wdata` are tied constants (read-only, word). There is
**no `atomic` output** — atomic cache-fill grouping (arbiter `i_req_atomic`) is
the I$'s concern; the top level ties `i_req_atomic = 0` when no I$ is present.

## Internal state

| Reg | Width | Meaning |
|---|---|---|
| `fifo[0:CAP-1]` | `CAP × 32` | ring buffer of fetched words — **words only, no per-entry PC** (holds the FIFO at the §7 area budget of `32·PREFETCH_DEPTH` DFF) |
| `head`, `tail` | ptr | ring indices; `count` distinguishes full/empty |
| `count` | `clog2(CAP)+1` | occupancy |
| `fetch_pc` | 32 | PC of the **next** word to request; `+4` on each accept |
| `head_pc` | 32 | PC of the current **head** word; `+4` on each pop — derives `instr_pc` without storing PC per entry |
| `outstanding` | 1 | a request is accepted and awaiting `rsp_valid` (bus is single-outstanding, §5.1) |
| `stale` | 1 | a redirect arrived while a request was outstanding → discard that word's response |
| `abort_hold` | 1 | hold `abort` from a redirect until the fresh stream's first request is accepted |

**Why two PC counters instead of a PC per entry:** fetches are sequential, so
the FIFO's words have consecutive PCs; `head_pc` and `fetch_pc` are the two ends
of that run. The invariant `fetch_pc − head_pc = 4·(words accepted but not yet
popped)` holds because *both* reset to `redirect_pc` on a redirect and a
discarded (stale) word advances neither — so `head_pc` is always exactly the
head word's PC.

## Datapath / control

### Issue condition (combinational)

```
want_fetch = !outstanding            // single-outstanding: one request in flight
          && !halt
          && !redirect_valid          // service the redirect first
          && (count < CAP)            // room to store the returning word
          && (fetch_pc[31] == 0);     // §4.4 region stop (see below)

req_valid = want_fetch;
req_addr  = fetch_pc;
req_we    = 1'b0;  req_size = 2'b10;  req_wdata = 32'b0;
```

Single-outstanding + `count < CAP` **at issue** guarantees the returned word
always has a slot: while a request is in flight no new one is issued, so `count`
only *falls* (via pops) until the response pushes.

### Registered updates (precedence: redirect > rsp > accept > pop)

- **accept** (`req_valid && req_ready`): `outstanding <= 1; fetch_pc <= fetch_pc + 4`.
- **rsp** (`rsp_valid`): `outstanding <= 0`; push `rsp_rdata` **unless** `stale`
  or `redirect_valid` this cycle (then discard — the stale word never enters the
  FIFO and never affects `instr_pc`, §4.4); `stale <= 0`.
- **pop** (`instr_valid && instr_ready && !redirect_valid`): advance `head`,
  `count <= count − 1`, `head_pc <= head_pc + 4`.
- **redirect** (`redirect_valid`, highest precedence): flush FIFO
  (`count <= 0`, `head/tail` reset); `fetch_pc <= redirect_pc`;
  `head_pc <= redirect_pc`; if `outstanding && !rsp_valid` set `stale <= 1`
  (discard the in-flight word when it returns); `abort_hold <= 1`.

`redirect_valid` is gated out of `want_fetch`, so no accept can occur in a
redirect cycle — `fetch_pc` is cleanly reloaded with `redirect_pc`.

### Core-facing outputs (combinational)

```
instr_valid = (count != 0);
instr       = fifo[head];
instr_pc    = head_pc;
```

### `abort` output

```
abort = halt || abort_hold;
```

`abort_hold` is set on redirect and cleared when the fresh stream's first
request is accepted. This covers the arbiter doc's "idle-with-CS-held" case:
while we wait for a stale response to drain (cannot issue — single-outstanding)
or while halted, `abort` tears down the held burst so `spi_active` does not stay
stuck high; once we present the new (discontinuous) request the controller
self-breaks the residual burst anyway.

**No abort on FIFO-full or region-stop.** When the FIFO is full or fetch has
reached the region boundary we simply drop `req_valid`, leaving `spi_mem_ctrl`
parked in `S_HOLD` with CS asserted, so a resumed fetch *continues* the burst
(32 vs 64 SPI clocks). That held CS is the entire point of the FIFO; aborting it
would downgrade every resumed fetch to a full random access.

### Region boundary — fetch never halts speculatively (§4.4)

Sequential prefetch stops issuing when `fetch_pc[31] == 1` (fetch PC has reached
the peripheral boundary `0x8000_0000`): it never speculatively touches the
peripheral or reserved regions. The "execute from peripheral/reserved region"
halt is raised by the **core** only when it actually attempts to consume an
instruction there (e.g. a redirect lands there) — never by a speculatively
prefetched word. Fetching from the *data* region (`addr[31:30] == 01`) is legal
and continues normally.

## Timing / latency

- Core outputs are combinational from the FIFO head and `head_pc`; a pop is a
  synchronous one-cycle advance.
- Redirect → refetch: the flush is same-cycle, but the first new word cannot be
  *requested* until any stale response drains (single-outstanding), then costs a
  full random access (command + address + word). This is the §4.3 "1-cycle
  bubble + refetch latency."
- Single `clk`, async active-low `rst_n` (repo convention). Reset:
  `count=0, outstanding=0, stale=0, abort_hold=0, fetch_pc=head_pc=RESET_PC`.

## `PREFETCH_DEPTH = 0`

`CAP = 1`: the FIFO degenerates to a single staging register. Whether a resumed
fetch still bursts depends on how fast the core consumes the head word (the SPI
controller decides from address continuity); the block does **not** force a
burst break after each word. This matches §4.4's "smallest, slowest"
characterization without special-casing the burst logic.

## Key decisions & rejected alternatives

1. **Two PC counters (`fetch_pc`/`head_pc`) vs. a PC per FIFO entry** — halves
   FIFO DFF and matches the §7 area budget; correctness rests on both resetting
   to `redirect_pc` together and discarded words touching neither.
2. **Discard-stale-response flag vs. a bus cancel** — the §5.1 protocol has no
   cancel (§4.4); the outstanding request is honored and its data dropped.
3. **`abort` only on redirect/halt, never on backpressure** — preserves the held
   burst for the common latency-hiding case; rejected always-pulsing `abort`
   (would downgrade every resumed fetch to a 64-clock random access).
4. **`CAP=1` for `PREFETCH_DEPTH=0`, natural burst behavior** — no forced abort
   after each word; the controller's continuity check decides, keeping the burst
   path uniform across depths.
