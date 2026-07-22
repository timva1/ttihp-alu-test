# `lsq.v` — load/store queue (posted stores + RAW forwarding + in-order drain)

Refinement of `docs/architecture.md` §4.5 (the LSQ), cross-referencing §4.1
(the LSU, its upstream producer), §5.1 (internal-bus protocol + region decode),
§5.4 (the D$, an inline downstream block), §2.2 (halt drain), and §8 (file
`core/lsq.v`). This document is the implementation contract for the module.

## Role & placement

The data-side counterpart of `prefetch.v` and the **sole owner of the data bus
port**. It decouples the core from SPI data latency (posted stores), performs
RAW store→load forwarding, and sequences all data accesses to the bus **strictly
in enqueue order**.

```
core(MEM) ⟷ lsu ⟷  lsq  ─ [D$] ─ bus_arbiter(d_*) ─ spi_mem_ctrl ─ SPI
                    └─────────────── (peripheral demux) ── periph bus
```

The LSU (§4.1) checks legality and formats accesses; the LSQ buffers/forwards/
drains them. The D$ (§5.4) and the peripheral-vs-memory demux sit **downstream**
of the LSQ and are invisible to it (see Key decisions 2–3).

## Key decisions

### 1. The FIFO holds posted **stores** only; a load is a single blocking transaction

§4.5 sketches a general FIFO of loads *and* stores "plus a destination tag for
loads." This module refines that down: `lsu.md` already committed to **loads
block the core in MEM, the core owns `rd`, no destination tag**. Because the
core stalls until `load_resp_valid`, **at most one load is ever in flight and it
is always the youngest access** — no store can be enqueued behind a pending
load. A load therefore never needs a FIFO slot or a tag; it is resolved against
the queue of older posted stores.

Consequences: load/store ordering is trivially correct (nothing can reorder past
the single blocking load), and the queue is a plain store FIFO. The "destination
tag for loads" from §4.5 is intentionally dropped, consistent with `lsu.md`.

**Rejected alternative:** loads occupying FIFO entries with tags — general, but
unused capability given loads block, and it would duplicate `rd` tracking the
core already does.

### 2. The D$ is a downstream **inline transparent** block; `lsq.v` has no D$ port

Matching the `lsu.md` diagram (`lsq ─ [D$] ─ arbiter`), the D$ lives on the
LSQ's bus path: hit / fill / hit-update happen transparently on the very
requests the LSQ issues. Because the LSQ drains strictly in order and a load's
bus access only fires once the store queue is empty (Key decision 4), the §4.5
/§5.4 invariants — "the D$ is never consulted while an older store is still
queued" and "all D$ interaction happens at the LSQ drain point, in program
order" — fall out **for free**, with no D$-specific logic in this module.

`lsq.v` therefore drives a single §5.1 data-master port and ties
`d_req_atomic = 0`: multi-word atomic cache fills are the D$'s concern, never
the LSQ's (the LSQ is single-outstanding, one word at a time). This keeps the
module fully independent of the not-yet-built `dcache.v`.

### 3. Peripheral routing lives downstream; the LSQ is region-aware only for two things

The LSQ drives one data-master port carrying the **full address**; a downstream
decode/demux routes peripheral→peripheral bus vs memory→D$/arbiter and merges
`rsp` back onto the single §5.1 response. The LSQ decodes `addr[31:30]` only to:

- **Never forward peripheral (or reserved) loads** — store→load forwarding
  applies to the memory region (code/data) only. A peripheral load always
  drains behind older stores and performs a **real bus access**, so MMIO read
  side effects (§6) always occur and never observe queued store data (§4.5).
  This is region-granular by design: everything at `addr[31]==1` is
  side-effecting MMIO, so region decode gives the guarantee for free without
  the LSQ carrying per-register volatility.
- **Assert `d_abort` (fetch-burst tear-down) only for memory-region requests** —
  peripheral accesses never touch SPI, so they must not preempt an in-flight
  prefetch burst (§5.1: peripheral accesses complete on the peripheral bus while
  a fetch continues undisturbed).

**Rejected alternative:** the LSQ owning the data-side decode and exposing two
master ports (memory + peripheral). More self-contained but couples the LSQ to
two downstream contracts; the single clean §5.1 port is preferred.

### 4. Forwarding rule (`LSQ_FORWARD = 1`): the youngest byte-overlapping store decides

On a pending load, scan the store FIFO **youngest → oldest**. The first store
whose byte range `[addr, addr + 2^size)` intersects the load's byte range is
decisive:

- **fully covers** — exact address equality (`store.addr == load.addr`) **and**
  `store.size ≥ load.size`, memory region — → **forward** the store's
  LSB-aligned `wdata` (the LSU extends by `load.size`), no bus access, load
  completes immediately.
- **partial overlap** — same word but different address, or a narrower store
  → **no forward**, the load waits for full drain.
- If **no** store overlaps → also a miss; the load waits for full drain.

Any forward **miss** waits until the store FIFO is empty (`count == 0`) and no
bus request is outstanding, then issues one bus read and returns
`d_rsp_rdata`. `LSQ_FORWARD = 0` removes the scan entirely — every load waits
for drain. The scan is at most `LSQ_DEPTH` (≤ 8) wide → a small youngest-first
priority mux.

Rationale for "youngest overlapping store decides": a younger store that
partially overwrites the load's bytes makes any older covering store stale for
those bytes; since the LSQ never merges partial writes, it conservatively stalls
to the drain point rather than forward a wrong value. A younger store that does
**not** touch the load's bytes is skipped, so an older covering store can still
forward.

### 5. `LSQ_DEPTH = 0` → storage-free blocking pass-through

The queue degenerates to **no FIFO storage at all**: a separate generate branch
(`g_passthrough`) drives each access straight to the bus and blocks the core
until `d_rsp_valid` — a store's `enq_ready` and a load's `load_resp_valid` both
pulse only on completion. This is the original in-order, one-outstanding
behavior, and it is *lower* area than a 1-entry ring (no slot register, no
pointers, no forwarding scan). `LSQ_DEPTH > 0` selects the posting-FIFO branch
(`g_queue`). Forwarding is meaningless at depth 0 (nothing is queued), so
`LSQ_FORWARD` is ignored there.

### 6. Timing/style mirrors `prefetch.v`

Combinational bus request from the FIFO head (a draining store) or from the
pending load at its drain point; a single sequential
`always @(posedge clk or negedge rst_n)` updates the FIFO, pointers, `count`,
and the `outstanding` flag. Single-outstanding on the bus (§5.1).

## Parameters

| Param | Values | Default | Meaning |
|---|---|---|---|
| `LSQ_DEPTH` | 0, 2, 4, 8 | 2 | Posted-store FIFO depth; 0 = single staging register (fully blocking). |
| `LSQ_FORWARD` | 0 \| 1 | 1 | Enable store→load forwarding; 0 drops the scan and every load waits for drain. |

## Interfaces

### Clock

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `clk` | in | 1 | |
| `rst_n` | in | 1 | Async active-low reset. |

### Enqueue (from LSU, §4.1)

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `enq_valid` | in | 1 | A legal access wants to enqueue (store) or issue (load). |
| `enq_we` | in | 1 | 1 = store, 0 = load. |
| `enq_size` | in | 2 | 00=B, 01=H, 10=W. |
| `enq_addr` | in | 32 | Byte address. |
| `enq_wdata` | in | 32 | LSB-aligned store data (size governs byte count). |
| `enq_ready` | out | 1 | FIFO has room for a store (= not full). |

Contract: a **store** posts when `enq_valid && enq_we && enq_ready` (the core's
`mem_accept`); the core continues. A **load** is held by the core
(`enq_valid && !enq_we` stays asserted) until `load_resp_valid`; `enq_ready` is
a don't-care to the core for loads.

### Load response (to LSU, §4.1)

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `load_resp_valid` | out | 1 | Load data available (forward hit, or bus read complete). |
| `load_resp_rdata` | out | 32 | LSB-aligned raw bytes (the LSU sign/zero-extends). |

### Core control / status

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `halt` | in | 1 | Core is entering HALTED (§2.2): stop accepting enqueues, keep draining. |
| `lsq_busy` | out | 1 | Queue non-empty (posted stores draining) → `dbg_lsq_busy`. |
| `load_pending` | out | 1 | A load is in flight/waiting → `dbg_mem_stall`. |
| `drained` | out | 1 | Queue empty and no bus access outstanding → gates HALTED (§2.2). |

### §5.1 data-master (to D$ / arbiter `d_*` port)

| Port | Dir | Width | Meaning |
|---|---|---|---|
| `d_req_valid` | out | 1 | Request present; held until `d_req_ready`. |
| `d_req_ready` | in | 1 | Slave accepts the request this cycle. |
| `d_req_addr` | out | 32 | Byte address (full, pre-demux). |
| `d_req_we` | out | 1 | 1 = store. |
| `d_req_size` | out | 2 | 00=B, 01=H, 10=W. |
| `d_req_wdata` | out | 32 | Store data, LSB-aligned. |
| `d_req_atomic` | out | 1 | Tied 0 (atomic fill groups are the D$'s concern, not the LSQ's). |
| `d_abort` | out | 1 | Tear down a held prefetch burst — asserted only for memory-region requests. |
| `d_rsp_valid` | in | 1 | One-cycle pulse: read data valid / write complete. |
| `d_rsp_rdata` | in | 32 | Load data, LSB-aligned. |

## Internal structure

- **Store FIFO** (ring buffer): entries `{addr, size, wdata}` (all `we = 1`),
  `head`/`tail` ring indices, `count` occupancy, `CAP` clamp (`LSQ_DEPTH==0 → 1`)
  exactly as `prefetch.v`.
- **`outstanding`**: at most one bus request in flight (§5.1); set on accept,
  cleared on its `d_rsp_valid`.
- **Store drain**: when the head is a store and the bus is free, drive `d_req`
  with `we=1`; pop on `d_rsp_valid` (write complete).
- **Pending-load path**: on a held `enq_valid && !enq_we`, evaluate forwarding
  (Key decision 4). On a **hit**, assert `load_resp_valid` with the forwarded
  data. On a **miss**, once `count==0 && !outstanding`, issue `d_req` with
  `we=0`; return `d_rsp_rdata` on `d_rsp_valid`.
- **Priority**: a pending load may only issue to the bus after the store queue
  has fully drained, so store drain has priority over a missed load; a store
  enqueue never races a load (loads block, Key decision 1).
- **Halt**: while `halt`, refuse new store enqueues (`enq_ready` low) but keep
  draining; `drained` rises when `count==0 && !outstanding` (and no pending
  load), which is what lets the core assert `halted` (§2.2).

## Timing

Store post: 1 cycle to enqueue (`enq_ready` high), then drains asynchronously to
the core. Store drain / load-miss bus read: single-outstanding request/response
on the §5.1 bus, `outstanding` held from accept to `d_rsp_valid`. Forward hit:
data available the cycle the load is evaluated against the queue (combinational
scan; `load_resp_valid` may be registered or combinational — see RTL). A missed
load's latency is (store-drain time) + (one bus read).
