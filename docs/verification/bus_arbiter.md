# `bus_arbiter` verification plan

Verification contract for `src/bus/bus_arbiter.v` (microarchitecture:
`docs/microarchitecture/bus_arbiter.md`, refining `docs/architecture.md` §5.1,
§5.4, §9). Kept in sync with the test code (`test/test_modules/bus_arbiter_tb.v`
+ `test/test_bus_arbiter.py`).

## Method

**cocotb** (single module — UVM is reserved for integrating >2 independently
developed submodules, §9). The testbench instantiates only `bus_arbiter` and
exposes every port. **Both masters and the slave are modelled in Python**, which
gives full cycle-level control of `req_ready`/`rsp_valid` timing and lets the
tests assert directly on the arbiter's grant decisions.

The real `spi_mem_ctrl` integration (handover self-break, real burst/CS timing)
is **not** re-tested here — that belongs to the later prefetch+arbiter
integration test (§9). This unit test targets the arbiter's own logic against
the §5.1 single-outstanding bus contract.

## Python harness

- **`Slave`** — single-outstanding §5.1 slave model with programmable
  `req_ready` backpressure and response latency. Drives `rsp_valid`/`rsp_rdata`
  a configurable number of cycles after each accept, tagging `rsp_rdata` with a
  value derived from the accepted `req_addr` so response *routing* is checkable.
- **`Master`** — per-port driver issuing request sequences with per-beat
  `atomic` / `abort` / `we` / `addr` / `size` / `wdata`.
- **`ArbiterModel`** — golden model mirroring the FSM (`granted` / `busy` /
  `locked`); predicts `sel`, forwarded request fields, `*_req_ready`,
  `*_rsp_valid`, and `burst_abort`. Used for directed checks and as the
  reference in the random test.

## Directed scenarios

| # | Scenario | Checks |
|---|---|---|
| 1 | Reset / idle | No requests → `req_valid` / `*_rsp_valid` / `burst_abort` all low |
| 2 | Instruction-only request, data idle | Forwarding, `i_req_ready` tracks `req_ready`, rsp routed to `i_rsp_valid`, correct `rdata` |
| 3 | Data-only request, instr idle | Symmetric to #2 |
| 4 | Both request same cycle | **Data wins**; `i_req_ready` low until data's transaction completes, then instr served |
| 5 | In-flight instr, data asserts mid-transaction | **No preemption**: `busy` pins `granted=INSTR` through its `rsp` (word granularity, §5.1); data served only after instr's `rsp` |
| 6 | Atomic 2-beat **instruction** fill, data requests between beats | **Lock holds off higher-priority data**: `beat0 atomic=1`, `beat1 atomic=0`; data waits until `beat1` completes; grant pinned across both (§5.4) |
| 6b | Atomic 2-beat **data** fill with a request gap, instr asserts during the gap | **Lock holds off lower-priority instr during a data-request gap**: after `beat0 (atomic=1)` completes, `d_req_valid` drops for a cycle while `i_req_valid` is high; instr must **not** be served — grant stays pinned to `DATA` until `beat1 (atomic=0)` completes. Stronger than #6: priority alone would not hold the grant here |
| 7 | Two non-atomic instr beats, data requests between | Control for #6: with `atomic=0` the data request **does** win between beats (no unintended pinning) |
| 8 | `burst_abort` routing | Owner's abort reaches `burst_abort`; the **idle master's abort is masked** (ignored); verified for both grant states |
| 9 | Response routing under broadcast `rdata` | Non-owner's `*_rsp_valid` stays low even though `rsp_rdata` is broadcast |
| 10 | Slave backpressure (`req_ready` held low N cycles) | Request fields stable, owner stable, `*_req_ready` tracks `req_ready`, no spurious switch |
| 11 | Back-to-back same-master stream | No arbiter-introduced bubbles; each request forwarded the cycle it is presented |
| 12 | Continuous data traffic | Instruction starves except in data gaps — confirms fixed priority is intentional (§5.1), documented as expected |

## Coverage backstop

One **randomized reference-model co-simulation** test: random
`req_valid` / `atomic` / `abort` on both ports and random `req_ready` /
response-latency on the slave over a few thousand cycles, with the
`ArbiterModel` checked against the DUT **every cycle**
(sel / forwarding / ready / rsp-routing / burst_abort). This exercises
interleavings the directed tests do not enumerate; the protocol is small and
deterministic, so a per-cycle equivalence check is stronger than sparse
assertions.

## Repo cocotb rules honored

- Clock restarted per-test (in each test's setup) — no module-level
  `_clock_started` guard.
- Every `@cocotb.test()` ends with an **unconditional** trailing `await`
  (placed after any `try`/`except`), so waveform-dump teardown is not corrupted.
