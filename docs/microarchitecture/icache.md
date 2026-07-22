# `icache.v` — read-only optional instruction cache (+ `cache_mem.v` storage)

Refinement of `docs/architecture.md` §5.4 (caches), cross-referencing §4.4
(prefetch — the upstream client), §5.1 (internal bus protocol + address decode),
§3 (parameters), §6 (`SYS_ID` fingerprint), and §8 (file `cache/icache.v`). This
document is the implementation contract for the module. It builds on the already
verified `prefetch.v` (`docs/microarchitecture/prefetch.md`) and `bus_arbiter.v`
(`docs/microarchitecture/bus_arbiter.md`), sitting between them on the
instruction bus.

## Role & placement

Read-only, optional instruction cache. A man-in-the-middle on the §5.1
instruction bus:

```
prefetch ─(upstream slave port)─ icache ─(downstream master port)─ bus_arbiter.i_* ─ spi_mem_ctrl ─ SPI
```

- **Upstream** (facing prefetch): the I$ *is* the bus slave. It accepts
  prefetch's `req_*` and returns `rsp_valid`/`rsp_rdata`, with exactly the
  semantics prefetch's downstream master already assumes (`req_we` tied 0,
  `req_size` word, single outstanding).
- **Downstream** (facing the arbiter): the I$ *is* the instruction master. It
  drives `i_req_*` / `i_req_atomic` / `i_abort` and consumes
  `i_req_ready`/`i_rsp_valid`/`i_rsp_rdata`.

`ICACHE_SIZE = 0` (the default) makes the module a pure pass-through: the
upstream port is wired straight to the downstream port, `i_req_atomic = 0`,
`i_abort = abort`, **zero flops, no `cache_mem` instantiated**. This keeps the
core-side contract identical whether or not a cache is present (§5.4).

The I$ is read-only by construction: no write port, no store/invalidate/snoop
logic. It assumes instructions never go stale — only reset clears it. That is
safe under `FLASH_RAM` (code region read-only in hardware) and is exactly the
documented self-modifying-code caveat under `RAM_ONLY` (§5.4). The I$ never sees
data-port traffic and there is no `FENCE.I` in v1.

**Address / region.** Decode sits *in front of* the caches (§5.1), so the I$
only ever sees code/data-region accesses (prefetch stops at the peripheral
boundary, `fetch_pc[31]==0`). The I$ tags/indexes `req_addr` **as given** —
region normalization (dropping `addr[31:30]` in `RAM_ONLY` so code/data aliases
share lines) is `soc_top`'s job upstream, not the cache's.

## Parameters

| Param | Values | Default | Meaning |
|---|---|---|---|
| `ICACHE_SIZE` | 0, 32, 64, 128, 256 (bytes) | 0 | Total data capacity; 0 ⇒ bypass |
| `CACHE_WAYS` | 1, 2 | 1 | 1 = direct-mapped, 2 = +1 LRU bit/set |
| `CACHE_BLOCK` | 4, 8 (bytes) | 4 | 1 or 2 words per line |
| `ICACHE_MEM_TECH` | 0, 1, 2 | 0 | Storage technology (see below) |

`ICACHE_MEM_TECH` selects how `cache_mem` realizes the tag/valid/data storage:

| Code | Name | Status in v1 |
|---|---|---|
| 0 | `FLIPFLOP` | implemented (generic flip-flops; ASIC-neutral, always available) |
| 1 | `IHP_SRAM` | reserved — TinyTapeout IHP sg13g2 SRAM macro (not implemented) |
| 2 | `ALTERA` | reserved — Altera/Intel FPGA block RAM (not implemented) |

The list is expected to grow. Selecting an unimplemented tech (1/2) halts
elaboration with `$fatal` inside `cache_mem` — the enum and its `SYS_ID`
encoding are real and reserved, but no build silently uses an unrealized tech.
`IHP_SRAM`/`ALTERA` also imply *synchronous* reads, which would require an extra
lookup pipeline stage in the FSM below; that FSM change is deferred with the
implementations (future work).

### Derived geometry

```
SETS           = ICACHE_SIZE / (CACHE_WAYS * CACHE_BLOCK)
WORDS_PER_LINE = CACHE_BLOCK / 4                 (1 or 2)
OFFW           = clog2(CACHE_BLOCK)              (2 or 3)   byte offset within a line
IDXW           = clog2(SETS)                                set index width
TAGW           = 32 - OFFW - IDXW
LINEW          = WORDS_PER_LINE * 32
```

- Index = `req_addr[OFFW +: IDXW]`, tag = `req_addr[31 : OFFW+IDXW]`.
- Word-select within a line = `req_addr[2]` (only meaningful when
  `WORDS_PER_LINE == 2`).

> **Doc erratum resolved.** §5.4's formula `sets = SIZE/(WAYS·BLOCK)` is the
> authority and is used here (SIZE = true total data bytes). Its worked example
> ("256 B, 2-way, 8 B → 16 lines, 8 sets, 3 index bits") is inconsistent with
> that formula and with the byte count; the correct figures are **32 lines, 16
> sets, 4 index bits** (32 lines × 8 B = 256 B). §5.4 is being corrected to
> match. All geometries in range yield `SETS ≥ 2`.

## Interface

```verilog
module icache #(
    parameter integer ICACHE_SIZE     = 0,      // 0/32/64/128/256 bytes
    parameter integer CACHE_WAYS      = 1,      // 1 | 2
    parameter integer CACHE_BLOCK     = 4,      // 4 | 8 bytes
    parameter integer ICACHE_MEM_TECH = 0       // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Upstream slave port (from prefetch) — §5.1 ----
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [31:0] req_addr,
    input  wire        req_we,         // tied 0 upstream (read-only)
    input  wire [1:0]  req_size,       // word
    input  wire [31:0] req_wdata,      // tied 0 upstream
    output wire        rsp_valid,
    output wire [31:0] rsp_rdata,
    input  wire        abort,          // prefetch's burst tear-down (halt/redirect)

    // ---- Downstream master port (to bus_arbiter i_*) — §5.1 ----
    output wire        i_req_valid,
    input  wire        i_req_ready,
    output wire [31:0] i_req_addr,
    output wire        i_req_we,       // tied 0
    output wire [1:0]  i_req_size,     // word
    output wire [31:0] i_req_wdata,    // tied 0
    input  wire        i_rsp_valid,
    input  wire [31:0] i_rsp_rdata,
    output wire        i_req_atomic,   // 1 = non-final beat of an atomic fill group
    output wire        i_abort         // held-burst tear-down (gated off during fill)
);
```

## Storage submodule `cache_mem.v`

A generic single-read / single-write storage primitive so tags, valid bits, and
data are not hard-wired as flip-flops (D$ reuses it too):

```verilog
module cache_mem #(
    parameter integer WIDTH          = 32,   // bits per entry
    parameter integer DEPTH          = 16,   // entries (= SETS)
    parameter integer MEM_TECH       = 0,    // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
    parameter         CLEAR_ON_RESET = 0     // 1 ⇒ async reset clears all entries
) (
    input  wire                     clk,
    input  wire                     rst_n,
    input  wire [clog2(DEPTH)-1:0]  raddr,
    output wire [WIDTH-1:0]         rdata,   // async (combinational) read
    input  wire                     we,
    input  wire [clog2(DEPTH)-1:0]  waddr,
    input  wire [WIDTH-1:0]         wdata
);
```

- `generate` on `MEM_TECH`. Only `FLIPFLOP` (0) is implemented: a `reg` array
  with **async read**, **sync write**, and — when `CLEAR_ON_RESET=1` — async
  reset that clears every entry. `MEM_TECH ∈ {1,2}` elaborates to an
  `initial $fatal(...)` "not yet implemented".
- Only the 1-bit **valid** instances set `CLEAR_ON_RESET=1` (they must come up
  cold). Tag/data instances use `CLEAR_ON_RESET=0` — no reset routing, saving
  area; their contents are don't-care while `valid=0`.

### How `icache` wires it

Per way (`generate for w in 0..CACHE_WAYS-1`):

| Instance | WIDTH | DEPTH | CLEAR_ON_RESET |
|---|---|---|---|
| `u_valid[w]` | 1 | SETS | 1 |
| `u_tag[w]` | TAGW | SETS | 0 |
| `u_data[w]` | LINEW | SETS | 0 |

- All ways read in parallel at `raddr = lookup_index` (async) → combinational
  hit detect.
- On fill completion, only the victim way's `we` pulses (`waddr = cur_index`),
  writing tag + full line + valid together (see fill buffer below).

## FSM

The bus is single-outstanding (§5.1): prefetch never has two requests in flight,
so the I$ services exactly one upstream transaction at a time. States:

- **S_IDLE** — `req_ready = 1`. On accept (`req_valid & req_ready`): latch
  `cur_addr ← req_addr`; combinationally over the indexed set compute
  `hit = |(valid[w] & (tag[w]==req_tag))` and the hit way.
  - **Hit** → latch the selected word (`hit_word ← data[hit_way][req_addr[2]]`),
    go **S_HIT**.
  - **Miss** → choose victim (first invalid way, else `lru[set]`), latch it and
    `cur_index`, `beat ← 0`, go **S_FILL_REQ**.
- **S_HIT** — pulse `rsp_valid=1`, `rsp_rdata=hit_word` for one cycle; update
  `lru[set]` so the hit way becomes MRU; → S_IDLE. *(1-cycle hit latency —
  required: prefetch's downstream model assumes accept and rsp land in different
  cycles.)*
- **S_FILL_REQ** — drive `i_req_valid`, `i_req_addr = line_base + (beat<<2)`,
  `i_req_size=word`, `i_req_we=0`, `i_req_atomic = (beat != LAST_BEAT)`. On
  `i_req_ready` → S_FILL_RSP.
- **S_FILL_RSP** — on `i_rsp_valid`, store the word into `fill_buf[beat]`. If
  `beat == LAST_BEAT`: commit the line (write `u_tag`, `u_data`, `u_valid` for
  the victim way; set `lru[set]` so the victim becomes MRU), go **S_MISS_RESP**;
  else `beat ← beat+1`, go S_FILL_REQ.
- **S_MISS_RESP** — pulse `rsp_valid=1`, `rsp_rdata = fill_buf[cur_addr[2]]` for
  one cycle; → S_IDLE.

`req_ready` is high only in S_IDLE. `rsp_valid` pulses only in S_HIT and
S_MISS_RESP (exactly one upstream response per accepted request).

### Fill details

- Whole-line, **in-order from the line base** (`line_base = cur_addr` with the
  block-offset bits cleared); no critical-word-first.
- `LAST_BEAT = WORDS_PER_LINE-1` (0 for `BLOCK=4` — a single, non-atomic beat).
- Fill words accumulate in `fill_buf` (`WORDS_PER_LINE` words, ≤64 flops) and are
  written to `u_data` as **one full-line write** at the last beat — so
  `cache_mem` needs no per-word write mask (clean 1R/1W, maps to real RAM). The
  requested word is returned from `fill_buf`, avoiding a read-after-write race.
- The line becomes `valid` only at the final commit → a preempted/aborted fill
  can never leave a partially-valid line (matches §5.4 "atomic fills, no partial
  lines").

### Replacement (`CACHE_WAYS=2`)

`lru[SETS]`, 1 bit/set, holds the way to evict next. Victim = first invalid way,
else `lru[set]`. On any touch of way `w` (hit or fill), `lru[set] ← ~w` (the
other way becomes the next victim). `CACHE_WAYS=1` carries no `lru` state.

## Redirect / abort / atomicity

- The I$ **always completes any in-flight fill and delivers exactly one upstream
  `rsp` per accepted request**, even across a redirect. The bus has no cancel, so
  this is mandatory; prefetch discards the stale word via its own `stale` flag
  (`docs/microarchitecture/prefetch.md`) while the freshly-filled line stays
  cached and useful.
- **`i_abort = abort && !fill_active`** where `fill_active` spans S_FILL_REQ +
  S_FILL_RSP. `abort`'s only job is tearing down a *held/idle* downstream burst
  (halt, or a redirect that lands on a hit and issues no downstream request). It
  must never fire mid-fill or it would break the arbiter's pinned grant
  (`locked` via `i_req_atomic`) and the burst's CS continuation. When the I$ is
  idle with `abort` still asserted, `i_abort` propagates and `spi_mem_ctrl`
  deasserts CS.

## Timing

- Hit: 1 cycle, never reaches the arbiter.
- Miss: `WORDS_PER_LINE` fill beats (a single atomic SPI burst) + 1 response
  cycle.
- Combinational: `req_ready`, tag-compare/hit, `rsp_valid`, all `i_req_*`.
  Everything else registered. Async active-low `rst_n` clears all `valid`
  (cold/empty on reset), matching the repo convention.

## `SYS_ID` fingerprint (§6)

`ICACHE_MEM_TECH` becomes a lossless field of `SYS_ID`, alongside a reserved D$
field (driven when `dcache.v` is built):

```
[23]    reserved (read 0)
[22:20] DCACHE_MEM_TECH  (0..7)
[19:17] ICACHE_MEM_TECH  (0..7)
```

`soc_top` pre-encodes both as 3-bit values into `periph_regs`
(`ICACHE_MEM_TECH_ENC` / `DCACHE_MEM_TECH_ENC`), mirroring the existing
fingerprint plumbing. See `docs/microarchitecture/periph_regs.md`.

## Rejected alternatives

- **Combinational (0-cycle) hits** — break prefetch's accept≠rsp assumption
  (its `outstanding` would never clear on a same-cycle accept+rsp). Rejected.
- **Critical-word-first fill** — extra addressing/mux for no measurable win at
  1–2 words per line. Rejected.
- **Shared cache module with the D$** — §5.4 splits them so the I$ carries no
  write datapath through synthesis; honored. Only the tech-agnostic *storage*
  (`cache_mem`) is shared.
- **Wide per-set memory with per-way write masks** — a single memory per set
  would need masked partial writes for fills; per-way instances + a fill buffer
  give clean full-width writes that map to real RAM. Rejected.
