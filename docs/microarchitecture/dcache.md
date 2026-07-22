# `dcache.v` — write-through optional data cache (+ shared `cache_mem.v` storage)

Refinement of `docs/architecture.md` §5.4 (caches), cross-referencing §4.5 (the
LSQ — the upstream client), §4.1 (the LSU — sub-word semantics), §5.1 (internal
bus protocol + address decode), §3 (parameters), §6 (`SYS_ID` fingerprint), and
§8 (file `cache/dcache.v`). This document is the implementation contract for the
module. It reuses the already-verified `cache_mem.v` storage submodule unchanged
and is structurally the `icache.v` FSM (`docs/microarchitecture/icache.md`)
**plus** a store datapath, sub-word lanes, and the `DCACHE_WRITE_POLICY` miss
behavior. It sits between the already-verified `lsq.v`
(`docs/microarchitecture/lsq.md`) and `bus_arbiter.v`
(`docs/microarchitecture/bus_arbiter.md`) on the data bus.

Everything the D$ shares with the I$ — derived geometry, per-way `cache_mem`
wiring, victim/LRU replacement, atomic whole-line fills, the `fill_buf`, and the
`d_abort = abort && !fill_active` gating — is kept line-for-line consistent with
`icache.v` so the correspondence is obvious. This document details only the role,
the interface, and the parts the I$ does **not** have (the store path and
sub-word lanes); for the shared machinery see `icache.md`.

## Role & placement

Optional, inline **transparent** block on the LSQ's data-bus path (§4.5 Key
decision 2): hit / fill / hit-update happen on the very requests the LSQ issues.

```
lsu ⟷ lsq ─(upstream slave port)─ dcache ─(downstream master port)─ bus_arbiter.d_* ─ spi_mem_ctrl ─ SPI
```

- **Upstream** (facing the LSQ): the D$ *is* the §5.1 data bus slave the LSQ's
  master port already drives (`req_valid`/`req_ready`, `req_addr`, `req_we`,
  `req_size`, `req_wdata`, `rsp_valid`/`rsp_rdata`, `abort`). Unlike the I$,
  `req_we` / `req_size` / `req_wdata` are **live**: loads and sub-word stores.
- **Downstream** (facing the arbiter): the D$ *is* the data master. It drives
  `d_req_*` / `d_req_atomic` / `d_abort` and consumes
  `d_req_ready` / `d_rsp_valid` / `d_rsp_rdata`.

Because the LSQ drains strictly in order and a load only reaches the bus once the
store queue is empty (`lsq.md` KD4), the §4.5/§5.4 invariants — "the D$ is never
consulted while an older store is still queued" and "all D$ interaction happens
at the LSQ drain point, in program order" — hold **for free**, with no
D$-specific ordering logic here.

**Address / region.** Region decode and the peripheral-vs-memory demux sit *in
front of* the D$ in `soc_top` (§5.1, §4.5 KD3): peripheral and reserved accesses
never reach the D$ port (they are architecturally uncacheable and never
forwarded), so the D$ only ever sees code/data-region accesses. Like the I$, the
D$ tags/indexes `req_addr` **as given** — region normalization (dropping
`addr[31:30]` in `RAM_ONLY` so code/data aliases share a line and the D$ stays
coherent across the aliases) is `soc_top`'s job upstream, not the cache's.

`DCACHE_SIZE = 0` (the default) makes the module a pure pass-through: the upstream
port is wired straight to the downstream port, `d_req_atomic = 0`,
`d_abort = abort`, **zero flops, no `cache_mem` instantiated**. This keeps the
core-side contract identical whether or not a cache is present (§5.4). The store
signals (`req_we` / `req_size` / `req_wdata`) pass straight through too.

## Parameters

| Param | Values | Default | Meaning |
|---|---|---|---|
| `DCACHE_SIZE` | 0, 32, 64, 128, 256 (bytes) | 0 | Total data capacity; 0 ⇒ bypass |
| `CACHE_WAYS` | 1, 2 | 1 | 1 = direct-mapped, 2 = +1 LRU bit/set (shared with I$) |
| `CACHE_BLOCK` | 4, 8 (bytes) | 4 | 1 or 2 words per line (shared with I$) |
| `DCACHE_WRITE_POLICY` | `"WRITETHROUGH"` \| `"WRITEALLOCATE"` | `"WRITETHROUGH"` | Store-**miss** behavior only (see below) |
| `DCACHE_MEM_TECH` | 0, 1, 2 | 0 | Storage technology (only 0 realized; 1/2 `$fatal` in `cache_mem`) |

`DCACHE_MEM_TECH` selects the `cache_mem` realization exactly as `ICACHE_MEM_TECH`
does (`0 = FLIPFLOP` implemented; `1 = IHP_SRAM`, `2 = ALTERA` reserved,
`$fatal` at elaboration, and implying synchronous reads — an extra lookup stage
deferred as future work). See `icache.md` for the full table.

### Derived geometry (identical to `icache.v`)

```
SETS           = DCACHE_SIZE / (CACHE_WAYS * CACHE_BLOCK)
WORDS_PER_LINE = CACHE_BLOCK / 4                 (1 or 2)
OFFW           = clog2(CACHE_BLOCK)              (2 or 3)   byte offset within a line
IDXW           = clog2(SETS)                                set index width
TAGW           = 32 - OFFW - IDXW
LINEW          = WORDS_PER_LINE * 32
LAST_BEAT      = WORDS_PER_LINE - 1              (0 or 1)
```

- Index = `req_addr[OFFW +: IDXW]`, tag = `req_addr[31 : OFFW+IDXW]`.
- Word-select within a line = `req_addr[2]` (only meaningful when
  `WORDS_PER_LINE == 2`).
- Byte-select within a word = `req_addr[1:0]` (drives the sub-word lanes below).

## Interface

```verilog
module dcache #(
    parameter integer DCACHE_SIZE      = 0,             // 0/32/64/128/256 bytes; 0 = bypass
    parameter integer CACHE_WAYS       = 1,             // 1 | 2
    parameter integer CACHE_BLOCK      = 4,             // 4 | 8 bytes
    parameter         DCACHE_WRITE_POLICY = "WRITETHROUGH", // store-miss policy
    parameter integer DCACHE_MEM_TECH  = 0              // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Upstream slave port (from lsq) — §5.1 ----
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [31:0] req_addr,
    input  wire        req_we,         // 1 = store  (live)
    input  wire [1:0]  req_size,       // 00=B, 01=H, 10=W (live)
    input  wire [31:0] req_wdata,      // LSB-aligned store data (live)
    output wire        rsp_valid,      // load data valid / write complete
    output wire [31:0] rsp_rdata,      // LSB-aligned load data (loads only)
    input  wire        abort,          // LSQ's burst tear-down (d_abort upstream)

    // ---- Downstream master port (to bus_arbiter d_*) — §5.1 ----
    output wire        d_req_valid,
    input  wire        d_req_ready,
    output wire [31:0] d_req_addr,
    output wire        d_req_we,       // 1 = store post (write-through)
    output wire [1:0]  d_req_size,     // word for fills; cur_size for store posts
    output wire [31:0] d_req_wdata,    // store data for posts; 0 for fills
    input  wire        d_rsp_valid,
    input  wire [31:0] d_rsp_rdata,
    output wire        d_req_atomic,   // 1 = non-final beat of an atomic fill group
    output wire        d_abort         // held-burst tear-down (gated off during fill)
);
```

## Storage submodule `cache_mem.v` (shared, unchanged)

The D$ instantiates the same generic `cache_mem` (1R async / 1W sync) the I$
uses, per way, with the same three instances (`u_valid` with
`CLEAR_ON_RESET=1`; `u_tag` and `u_data` with `CLEAR_ON_RESET=0`). No masked or
per-byte write port is added — sub-word store updates are resolved by a
read-modify-write that writes the **whole line** (see below), so `cache_mem`
stays a clean 1R/1W primitive that maps to real RAM.

| Instance | WIDTH | DEPTH | CLEAR_ON_RESET |
|---|---|---|---|
| `u_valid[w]` | 1 | SETS | 1 |
| `u_tag[w]` | TAGW | SETS | 0 |
| `u_data[w]` | LINEW | SETS | 0 |

All ways read in parallel at `raddr = req_index` (async) → combinational hit
detect. A cache write pulses `cache_we[w]` for exactly one way at
`waddr = cur_index`, writing tag + full line + valid together.

## Sub-word lanes (the store/load transform the I$ lacks)

The cache stores full **words** (a line is `WORDS_PER_LINE` words; word `i`'s
lane `b` is the byte at `word_base + b`, little-endian). The §5.1 bus is
LSB-aligned sub-word — confirmed against `spi_mem_ctrl.v`, which starts its SPI
transfer *at the byte address* and fills/consumes lanes low-first, so a byte
access to `addr` uses `rsp_rdata[7:0]` / `req_wdata[7:0]` regardless of
`addr[1:0]`. Because the D$ answers hits without reaching the controller, it must
reproduce that lane behavior:

- **Load extract (read lane).** From the selected word `word_sel` of the line,
  `rsp_rdata = word >> (req_addr[1:0] * 8)` places the requested byte/half in the
  low lane, exactly what the controller would have returned (the LSU then
  sign/zero-extends, §4.1). Word loads have `addr[1:0]==0` ⇒ no shift. The same
  extract applies to a hit word and to the fill-buffer word on a miss.
- **Store merge (write lane, read-modify-write).** A store updates only the
  addressed bytes of its word. From `req_size` + `req_addr[1:0]` form a 4-bit
  byte-enable `bsel`; the merged word is
  `(cur_word & ~bmask) | ((req_wdata << (addr[1:0]*8)) & bmask)`, where `bmask`
  expands `bsel` to bits and `cur_word` is the current cached word (async read
  from `cache_mem` on a hit, or the just-filled word on a write-allocate). The
  merged word is spliced back into the full line and written as **one full-line
  `cache_mem` write** — no per-byte write-enable needed in `cache_mem`.

`bsel` by size (before shifting by `addr[1:0]`): B → `0001`, H → `0011`, W →
`1111`; shifted left by `addr[1:0]` to land on the addressed bytes.

## Write policy — write-through, always (§5.4)

Every store **posts to memory** downstream with its **original** `size` / `wdata`
(byte-accurate write-through); there are no dirty bits and no writeback bursts —
SPI stays the single source of truth and the LSQ remains the one serializer of
writes. `DCACHE_WRITE_POLICY` selects only the store-**miss** behavior:

- **`"WRITETHROUGH"`** (default, no-write-allocate): a store miss goes straight
  to the memory post and does **not** touch the cache.
- **`"WRITEALLOCATE"`**: a store miss first fills the line (one `CACHE_BLOCK`
  atomic SPI burst read), merges the store bytes into the filled line at commit,
  then posts the store to memory. Helps store-then-load patterns (stack frames,
  spills) at the cost of a fill burst per store miss.

A store **hit** always updates the line (RMW) *and* posts to memory, under both
policies. Neither policy is write-back, and the parameter never changes
architecturally-visible results (§3) — only which lines are resident.

## FSM

Single-outstanding upstream (§5.1): the LSQ never has two requests in flight, so
the D$ services exactly one upstream transaction at a time. States S_IDLE /
S_HIT / S_FILL_REQ / S_FILL_RSP / S_MISS_RESP mirror `icache.v`; **S_STORE /
S_STORE_RSP are new** (the memory post + write-complete ack).

- **S_IDLE** — `req_ready = 1`. On accept (`req_valid & req_ready`): latch
  `cur_addr ← req_addr`, `cur_we ← req_we`, `cur_size ← req_size`,
  `cur_wdata ← req_wdata`; combinationally compute `hit`/`hit_way` over the
  indexed set.
  - **Load hit** (`!req_we & hit`) → latch the extracted word
    (`hit_word ← extract(hit_line[word_sel], req_addr[1:0])`), go **S_HIT**.
  - **Load miss** (`!req_we & !hit`) → choose victim, latch it and `cur_index`,
    `beat ← 0`, go **S_FILL_REQ** (with `cur_we = 0`).
  - **Store hit** (`req_we & hit`) → pulse `cache_we[hit_way]` **this edge** with
    the RMW-merged line (tag unchanged, valid stays 1), go **S_STORE** to post to
    memory.
  - **Store miss, `WRITETHROUGH`** (`req_we & !hit`) → go **S_STORE** directly;
    the cache is untouched (no-write-allocate).
  - **Store miss, `WRITEALLOCATE`** (`req_we & !hit`) → choose victim, `beat ← 0`,
    go **S_FILL_REQ** (with `cur_we = 1`).
- **S_HIT** — pulse `rsp_valid=1`, `rsp_rdata=hit_word` for one cycle; MRU-update
  `lru[set]` for the hit way; → S_IDLE. *(1-cycle load-hit latency, matching the
  I$ and the accept≠rsp bus assumption.)*
- **S_FILL_REQ** — drive `d_req_valid`, `d_req_addr = line_base + (beat<<2)`,
  `d_req_size = word`, `d_req_we = 0`, `d_req_wdata = 0`,
  `d_req_atomic = (beat != LAST_BEAT)`. On `d_req_ready` → S_FILL_RSP.
- **S_FILL_RSP** — on `d_rsp_valid`, store the word into `fill_buf[beat]`. At
  `beat == LAST_BEAT`, commit the line to the victim way (write `u_tag`,
  `u_data`, `u_valid`; set `lru[set]` so the victim becomes MRU). The committed
  line data is the filled words **with the store bytes merged into the addressed
  word when `cur_we = 1`** (write-allocate) so the line is written once
  already-updated. Then: `cur_we = 0` → **S_MISS_RESP**; `cur_we = 1` →
  **S_STORE**. Otherwise `beat ← beat+1`, go S_FILL_REQ.
- **S_MISS_RESP** — pulse `rsp_valid=1`,
  `rsp_rdata = extract(fill_buf[cur_word_sel], cur_addr[1:0])` for one cycle
  (loads only); → S_IDLE.
- **S_STORE** — drive the memory post: `d_req_valid`, `d_req_we = 1`,
  `d_req_addr = cur_addr`, `d_req_size = cur_size`, `d_req_wdata = cur_wdata`,
  `d_req_atomic = 0`. On `d_req_ready` → **S_STORE_RSP**.
- **S_STORE_RSP** — on `d_rsp_valid` (write complete), pulse upstream
  `rsp_valid=1` for one cycle (the write-complete ack; `rsp_rdata` is
  don't-care for stores) → S_IDLE.

`req_ready` is high only in S_IDLE. `rsp_valid` pulses in S_HIT, S_MISS_RESP,
and S_STORE_RSP — exactly one upstream response per accepted request (load data,
or write-complete).

### Fill details (as `icache.v`)

Whole-line, in-order from the line base (`line_base = cur_addr & BLK_MASK`), no
critical-word-first. Fill words accumulate in `fill_buf` (`WORDS_PER_LINE`
words) and are written as one full-line write at the last beat; the line becomes
`valid` only at commit, so a preempted/aborted fill can never leave a
partially-valid line (§5.4 atomic fills). For a load miss the requested word is
returned from `fill_buf` (avoiding a read-after-write race); for a write-allocate
store the store bytes are merged into `fill_buf`'s addressed word at commit.

### Replacement (`CACHE_WAYS = 2`, as `icache.v`)

`lru[SETS]`, 1 bit/set = the way to evict next. Victim = first invalid way, else
`lru[set]`. On any touch of a way (load hit, store hit, or fill commit),
`lru[set] ← ~way`. `CACHE_WAYS = 1` carries no `lru` state.

## Redirect / abort / atomicity

- The D$ **always completes any in-flight fill and delivers exactly one upstream
  `rsp` per accepted request**; the bus has no cancel.
- **`d_abort = abort && !fill_active`**, where `fill_active` spans
  S_FILL_REQ + S_FILL_RSP — identical to the I$. `abort` (the LSQ's `d_abort`,
  which tears down a *held/idle* prefetch burst at the arbiter) must never fire
  mid-fill or it would break the arbiter's pinned grant (`locked` via
  `d_req_atomic`). It **is** allowed to pass during S_STORE/S_STORE_RSP: a store
  post is an ordinary single (non-atomic) access, exactly what the LSQ itself
  would have issued, so it never holds a burst the abort must protect.

## Timing

- Load hit: 1 cycle, never reaches the arbiter.
- Load miss: `WORDS_PER_LINE` fill beats (one atomic SPI burst) + 1 response
  cycle.
- Store hit: 1-cycle cache update (RMW), then the memory post
  (S_STORE → S_STORE_RSP, one bus write). The upstream write-complete ack lands
  only after the SPI write finishes — same visible latency as the cacheless path
  (the LSQ is the posting layer; the D$ adds no posted-write buffer).
- Store miss, WRITETHROUGH: just the memory post.
- Store miss, WRITEALLOCATE: `WORDS_PER_LINE` fill beats + the memory post.
- Combinational: `req_ready`, tag-compare/hit, `rsp_valid`, all `d_req_*`, the
  load-extract and store-merge lanes. Everything else registered. Async
  active-low `rst_n` clears all `valid` (cold/empty on reset).

## `SYS_ID` fingerprint (§6)

`DCACHE_MEM_TECH` fills the already-reserved `SYS_ID[22:20]` field and
`DCACHE_WRITE_POLICY` the existing `SYS_ID[4]` bit
(0=WRITETHROUGH, 1=WRITEALLOCATE). `soc_top` pre-encodes both into `periph_regs`
(`DCACHE_MEM_TECH_ENC` alongside the I$'s field), mirroring the existing
fingerprint plumbing described in `icache.md` / `periph_regs.md`. No register
work happens inside this module.

## Rejected alternatives

- **A byte-write-mask port on `cache_mem`** — would let a sub-word store write
  just its bytes, but complicates the shared 1R/1W primitive and its mapping to
  real RAM. The read-modify-write full-line write keeps `cache_mem` exactly as
  the I$ verified it. Rejected.
- **Fill-then-separate-update on a write-allocate store** (two cache writes) —
  merging the store bytes into the line at fill commit does it in one write.
  Rejected the two-write version as pure overhead.
- **A posted-write buffer inside the D$** (ack write-complete on cache update,
  drain the memory post behind it) — would break single-outstanding and
  duplicate the LSQ's posting role for no architectural gain. Rejected; the D$
  acks write-complete only when SPI confirms.
- **Write-back with dirty bits** — §5.4 mandates write-through (SPI is the single
  source of truth; the LSQ serializes all writes). Rejected.
- **Shared cache module with the I$** — §5.4 splits them so neither drags the
  other's datapath through synthesis; only the tech-agnostic `cache_mem` storage
  is shared. Honored.
