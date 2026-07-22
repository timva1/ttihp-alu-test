# `prefetch.v` verification plan

Verification contract for the sequential prefetch unit
(`docs/microarchitecture/prefetch.md`, refining `docs/architecture.md` §4.4).
Bottom-up unit verification per §9 item 1 ("prefetch + arbiter … stale-response
discard after a redirect, data-beats-fetch priority …"); the arbiter half is
already covered by `test_bus_arbiter`, so this plan targets `prefetch.v` in
isolation.

## Tooling: cocotb (not UVM)

A single module verified against a testbench-modeled §5.1 bus and core — not an
integration of >2 independently-developed submodules — so the UVM trigger does
not apply. Uses the repo's `test_<name>` pattern
(`test/test_modules/prefetch_tb.v` + `test/test_prefetch.py`, run via
`make -B test_prefetch`), observing the repo cocotb rules (unconditional trailing
`await` in every test, clock restarted per-test).

## Testbench structure

Following the `spi_mem_ctrl_tb` convention, `prefetch_tb.v` instantiates **four
DUTs in one build**, one per `PREFETCH_DEPTH` ∈ {0, 2, 4, 8}
(`dut_d0/d2/d4/d8`), each with its own core-facing and bus ports. The Python
side has a `Prefetch` harness class that binds to one DUT's signal prefix, so a
test targets a specific depth or loops over all four. This avoids compile-time
parameter juggling from cocotb.

The Python harness plays **both** neighbors of the DUT:

- **Core side** — drives `instr_ready`, `redirect_valid`/`redirect_pc`, `halt`;
  observes `instr_valid`/`instr`/`instr_pc`.
- **Bus slave side** (`BusSlave` model) — a single-outstanding §5.1 slave
  coroutine: asserts `req_ready` per a configurable policy, and after a
  configurable latency pulses `rsp_valid` for one cycle with
  `rsp_rdata = mem[addr]`, where `mem[pc]` is a recognizable function of the PC
  (e.g. `pc ^ 0xC0DE_0000`). It models only the protocol (accept → later
  response), **not** SPI or bursts — the prefetcher never observes bursts, only
  `req_ready`/`rsp_valid` and drives `abort`. It honors "every accepted request
  eventually responds" even across an `abort`.

## Golden-model scoreboard (backbone)

Black-box invariant, no FIFO-internals modeling:

> The k-th word the core pops since the most recent redirect (or reset) has
> `instr_pc == base_pc + 4·k` and `instr == mem[instr_pc]`, where `base_pc` is
> `RESET_PC` or the last `redirect_pc`.

The scoreboard tracks `expected_pc`, checks each observed pop, adds 4 on pop, and
resets to `redirect_pc` on redirect. This alone catches ordering errors, a stale
word leaking into the stream, and wrong-PC bugs, without peeking inside the DUT.

## Directed scenarios

1. **Reset + sequential fill** — from `RESET_PC`, DUT issues reads at
   `PC, PC+4, …`; FIFO fills; popped stream matches the golden model; the DUT
   never runs `req_addr` more than `CAP` words ahead of the last pop (occupancy
   never exceeds `CAP`).
2. **Backpressure / FIFO-full** — core stops popping; `req_valid` deasserts at
   capacity and **`abort` stays low** (burst held, not torn down — decision #3).
3. **Steady-state drain** — pop every cycle it is valid; the stream stays correct
   and continuous.
4. **Redirect, no request outstanding** — flush, refetch from `redirect_pc`; the
   first popped word has `instr_pc == redirect_pc`; `abort` asserts from the
   redirect until the fresh stream's first accept, then clears.
5. **Redirect with a request in flight — stale discard (headline §4.4 check)** —
   arrange an accepted-but-unanswered request (slave latency), assert redirect;
   the in-flight word **never** appears in the popped stream, the stale `rsp` is
   swallowed, `outstanding` clears, and fetching resumes from `redirect_pc`;
   `abort` is held through the stale-wait window (idle-with-CS-held case).
6. **Redirect coincident with `rsp_valid`** — the returning word arrives the same
   cycle as the redirect → discarded, not pushed.
7. **Halt** — assert `halt`: issuing stops and `abort` asserts; a request already
   in flight completes and **is** pushed (halt, unlike redirect, is not a flush);
   deassert `halt` and confirm fetching resumes with the stream intact.
8. **Region boundary stop (§4.4)** — drive the stream so `fetch_pc` reaches
   `0x8000_0000`: the DUT never issues a request with `req_addr[31] == 1`,
   already-fetched sub-boundary words stay consumable, and it does not halt on its
   own.
9. **Data-region fetch is legal** — a redirect to `0x4000_0000` proceeds normally
   (`addr[31] == 0`).
10. **Depth-0 (`CAP = 1`)** — run scenarios 1/3/4/5 against `dut_d0`: exactly one
    word held at a time; the stream is still correct.

## Randomized stress

Per depth, a long run driving random `instr_ready` (probabilistic pop), random
word-aligned redirects into the code/data regions, random `halt` pulses, and
randomized slave latency (`req_ready` delay + `rsp` latency), all checked live
against the golden-model scoreboard. Plus an assertion that `abort` is never
asserted while the FIFO is merely full with no halt/redirect pending (guards
decision #3).

## Coverage focus

The tricky timing corners — stale-discard, redirect==rsp same cycle,
halt-while-outstanding, region-boundary — are directed; the pointer/full-empty
math across all four depths and the ordering guarantee are covered by the
randomized golden-model runs.
