# `lsq.v` verification plan

Verification contract for `src/core/lsq.v` (refines `docs/architecture.md` §4.5;
implementation doc `docs/microarchitecture/lsq.md`). Test code:
`test/test_modules/lsq_tb.v` + `test/test_lsq.py`, run with `make -B test_lsq`.

## Method: cocotb

A single module verified in isolation against a cocotb bus-slave model and an
enqueue driver — not the ">2 independently-developed submodules" case that would
call for UVM.

## Harness

One `lsq_tb` instantiates four parameter variants (repo multi-DUT convention),
each reachable by a signal prefix; `test/test_lsq.py` binds to one at a time and
plays both neighbours (the LSU/core on the enqueue port, a §5.1 slave on `d_*`):

| Prefix | instance | `LSQ_DEPTH` | `LSQ_FORWARD` | Exercises |
|---|---|---|---|---|
| `d2f1_` | `dut_d2f1` | 2 | 1 | baseline: posting, forwarding, backpressure |
| `d8f1_` | `dut_d8f1` | 8 | 1 | deep queue, long store bursts |
| `d2f0_` | `dut_d2f0` | 2 | 0 | forwarding disabled (every load drains first) |
| `d0_`   | `dut_d0`   | 0 | 1 (ignored) | storage-free blocking pass-through |

The testbench also exposes each depth>0 DUT's internal `count` (a hierarchical
`wire` tap into the `g_queue` generate block) for occupancy / FIFO-full checks;
the module interface itself is untouched.

## Neighbour models

- **Enqueue driver** (plays the LSU/core, honouring the blocking-load protocol):
  - `post_store(addr, size, data)` — holds `enq_valid & enq_we` until the post is
    accepted (`enq_ready` sampled high at a rising edge). Uniform across depths:
    at depth>0 it posts the next cycle, at depth 0 it blocks until the write
    completes.
  - `do_load(addr, size)` — holds `enq_valid & !enq_we` until `load_resp_valid`,
    captures `load_resp_rdata`, and **issues nothing else until then** (loads
    block; the invariant the stores-only FIFO relies on). Reports whether a load
    bus read (`d_req_valid & !d_req_we`) occurred, so forward-vs-bus is checked.
- **Bus-slave** (autonomous §5.1 slave on `d_*`, configurable `req_ready`/
  `rsp_valid` latency, single-outstanding by construction):
  - memory region (`addr[31]==0`): writes update a byte-addressable backing
    store; reads return its bytes, LSB-aligned per `size`.
  - peripheral region (`addr[31:30]==10`): reads return a **device sentinel**
    (`periph_read(addr,size)`) distinct from any stored value, so a peripheral
    read is provably a real bus access to the device, never queued store data.

## Reference model (scoreboard)

Because forwarding is architecturally invisible (§3), a **memory-region** load
must return the byte values of all older stores applied **in program order**
(= enqueue order, since loads block) — identically whether it forwarded or
drained-then-read. So the scoreboard keeps only an **in-order byte image**
updated at each `post_store`, and predicts every memory load from it. A
**peripheral** load is predicted from `periph_read` instead. The *mechanism*
(forward hit → no bus read; peripheral / miss → real bus read) is asserted
separately by `do_load`'s bus-read report. At end of a run the slave's backing
memory is cross-checked against the reference image.

## Directed scenarios

1. **Reset/idle** — after reset with no traffic: `drained`=1, `lsq_busy`=0,
   `load_pending`=0, `d_req_valid`=0.
2. **Single store post → drain** — `enq_ready` posts it, the store reaches the
   bus and updates memory; `lsq_busy` high while draining, `drained` returns.
3. **Store burst / full** — fill the FIFO: `enq_ready` drops at full (depth>0),
   `count` never exceeds `CAP`, stores drain in **FIFO order**, and two stores to
   the **same address both reach memory** (no coalescing).
4. **Forward hit (cover)** — store then load same address for size pairs
   W→W / W→H / W→B / H→B / B→B: `load_resp_valid` returns forwarded data with
   **no bus read**.
5. **Forward miss — partial overlap** — `SH@X` then `LW@X`; and `SB@X+1` then
   `LW@X` (same word, different addr): **no forward**, the load waits for drain
   then reads memory.
6. **Forward miss — no overlap** — a load to an address no queued store touches
   still waits until the queue drains (`count==0`) before its bus read.
7. **Youngest-overlapping store decides** — (a) two stores to the same address,
   load forwards the **newer** value; (b) `SW@X` then `SB@X` then `LW@X`: the
   youngest overlap (`SB`) does not cover a word → **stall**, not forward the
   older `SW`.
8. **Peripheral never forwards** — `SW` then `LW` at `0x8000_0000`: no forward, a
   **real bus read** returns the device sentinel; a store→load to the *same*
   peripheral address still reads the device, not the stored value.
9. **Region-gated `d_abort`** — asserted on a memory-region request, de-asserted
   on a peripheral request.
10. **Backpressure / single-outstanding** — slow `req_ready`/`rsp_valid`: at most
    one request in flight, correct handshake throughout.
11. **`LSQ_FORWARD=0`** (`d2f0_`) — even an exact-match store→load does **not**
    forward; the load drains first, the bus read returns the written value.
12. **Depth-0 pass-through** (`d0_`) — a store's `enq_ready` and a load's
    `load_resp_valid` pulse **only on completion** (blocking); one outstanding;
    no forwarding.
13. **Halt/drain** (§2.2) — with stores queued, assert `halt`: `enq_ready` drops
    (no new posts), the queue keeps draining, `drained` rises only when empty and
    idle.

## Randomized stress

Per instance: bounded-random legal sequences of stores/loads (mixed sizes;
addresses clustered into a few words to force overlaps and forwarding; occasional
peripheral access) under the blocking-load protocol and randomized bus latency.
Every memory-load result is checked against the in-order reference image, and the
final backing memory against the image.

## Coverage focus

All four size-pair cover/partial cases, youngest-wins priority, forward-on vs
-off paths, peripheral-vs-memory divergence, FIFO full/empty boundaries, and
single-outstanding under backpressure.

## Repo cocotb rules observed

Per-test clock restart in `setup()` (no module-level `_clock_started` flag); a
module-scope handle retires the autonomous bus slave before each new one and at
`finish()`, so no `start_soon` writer is live in the return delta; every
`@cocotb.test()` ends with an unconditional trailing `await`.
