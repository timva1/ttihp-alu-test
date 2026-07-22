# `cpu_core` verification plan

Verification contract for `src/core/cpu_core.v` (multi-cycle RV32E core).
Refines `docs/architecture.md` §9 (verification strategy) and §2.2/§4.1/§4.2/
§4.4/§4.5 (the behavior under test). Tracks
`docs/microarchitecture/cpu_core.md`.

## Method: cocotb (not UVM)

`cpu_core` instantiates four submodules (`decoder`, `alu`, `register_file`,
`lsu`), but each is an already-verified library block; the **novel logic under
test is the control FSM**. The environment around the core — the prefetch FIFO
and the load/store queue — is modeled **behaviorally in Python** so the bench
can precisely control fetch/load latency and store backpressure. The UVM
trigger ("integrating >2 independently-developed submodules") applies to the
later `soc_top` integration (§9 step 2), not here.

## Harness

- **`test/test_modules/cpu_core_tb.v`** — instantiates the core **three times**
  in one build (the `lsq_tb.v` multi-DUT pattern), each config reachable by a
  signal prefix; `test_cpu_core.py` binds to one at a time:
  - `a_` / `dut_a` : `ENABLE_SUBWORD=1, MEM_CONFIG="FLASH_RAM"` (baseline — the
    full suite runs here).
  - `b_` / `dut_b` : `ENABLE_SUBWORD=0, MEM_CONFIG="FLASH_RAM"` (subword
    disabled — targeted subset).
  - `c_` / `dut_c` : `ENABLE_SUBWORD=1, MEM_CONFIG="RAM_ONLY"` (code region
    writable — targeted subset).
  `RV32E=1`, `CORE_ARCH="MULTICYCLE"` fixed. Non-core parameters
  (`PREFETCH_DEPTH`, `LSQ_DEPTH`, caches, `OPT_GOAL`) live in the modules the
  behavioral models stand in for and are out of scope here.
- **`test/test_cpu_core.py`** — two behavioral models plus a reference:
  - **`PrefetchModel`** — instruction memory (`pc → word`); presents
    `instr_valid/instr/instr_pc`, advances `pc += 4` when it observes an
    `instr_ready` pop, and re-points `pc = redirect_pc` on `redirect_valid`
    (flush). Optional fetch-bubble latency to exercise FETCH stall.
  - **`LsqModel`** — byte-addressable data memory. Drives `enq_ready`
    (store-room, forced low to test full-queue stall), posts accepted stores
    into an in-order FIFO that drains to memory after a latency, answers a load
    only once the store FIFO is empty (program-order memory) and after a load
    latency by pulsing `load_resp_valid`/`load_resp_rdata` (LSB-aligned; the LSU
    extends). `lsq_empty` (= drained) tracks store FIFO empty + no pending
    load, driving the §2.2 halt gate.
  - **`RV32E` Python reference** — a compact interpreter used by the
    integration and randomized tests to predict register-file and memory state.
  - **Encoding helpers** `enc_r/i/s/b/u/j` build programs as hand-encoded
    words (no gcc dependency; gcc-assembled directed tests and riscv-arch-test
    are the *core-level*/compliance layers of §9, not this unit).
- **Timing discipline.** One `env` coroutine drives the whole behavioral
  environment, synchronized as: sample the core's combinational outputs in
  `ReadOnly` of cycle *N* (`instr_ready`, `redirect_valid/pc`, `enq_*`,
  `halt`), then on the next `RisingEdge` apply the model updates those outputs
  imply and drive inputs for cycle *N+1*. This "sample pre-edge, apply at edge"
  scheme keeps the presented instruction stable through the cycle the core
  latches it, and matches the core's posedge sampling.
- **Observation.** Architectural results are checked two ways: (a) the
  `LsqModel` memory after test programs store a signature (the §9
  signature+EBREAK convention), and (b) a hierarchical peek of the internal
  register file (`dut_<x>.g_multicycle.u_rf.regs[i]`) for direct `rd` checks.

## Scenarios (what / why)

Directed, unless noted. Each ends with the repo-mandated unconditional trailing
`await`, and every test restarts the clock + env in its own setup.

1. **ALU register ops** — all ten `{mod,funct3}` ops; `rd = f(rs1,rs2)`.
   *Primary-pass datapath + full `alu_op` wiring across the re-encoded table.*
2. **ALU immediate ops** — `ADDI…ANDI`, `SLLI/SRLI/SRAI` (mod bit → SRAI vs
   SRLI). *Immediate formats + shift decode.*
3. **LUI / AUIPC** — `rd=imm` (RES_IMM, ALU bypassed) / `rd=pc+imm` (RES_ALU,
   PC operand). *`result_sel` mux.*
4. **Loads** — `LW`, and `LB/LH/LBU/LHU` (baseline config): address = rs1+imm,
   MEM load-wait, LSU sign/zero extension → `rd`. *Load path + extension.*
5. **Stores** — `SW`, `SB/SH`: posted enqueue with correct `addr/size/wdata`;
   the core continues without stalling when the queue has room.
   *Store post + enqueue formatting.*
6. **Branches** — all six, both polarities, signed vs unsigned. Taken →
   redirect to `PC+imm` and continue at the target; not-taken → fall through,
   **no** redirect. *Compare eval, EXECUTE2 target, redirect-only-on-taken.*
7. **JAL / JALR** — redirect to target, `rd = PC+4` link (EXECUTE2, no second
   adder); JALR clears bit 0; **JALR to an odd `rs1+imm` is not a halt**.
   *Link path + bit-0 clear.*
8. **FENCE** — NOP bubble; PC advances, no architectural change.
9. **Halt causes** (each drives `halted`): illegal encoding (bad opcode,
   M-ext `funct7`, `x16`–`x31` under RV32E); `ECALL`/`EBREAK`; misaligned
   load/store (**and the access never posts** — memory unchanged); store to the
   read-only code region (baseline `FLASH_RAM`) and reserved-region access;
   misaligned control transfer (`target[1]`); execute-from-peripheral/reserved
   (`target[31]`).
10. **Two-step halt / drain** — with a store still pending (`lsq_empty=0`), a
    halt cause asserts `halt` immediately (fetch stops) while `halted` stays
    low until `lsq_empty` rises (§2.2).
11. **Queue-full stall** — `LsqModel` withholds `enq_ready`; the core stalls in
    MEM, then posts and continues when room appears.
12. **Load-latency / FETCH-stall robustness** — delayed `load_resp` and delayed
    `instr_valid`; no spurious progress, and a load is issued exactly once.
13. **Integration mini-program** — a loop (e.g. sum 1..N) that stores a
    signature and executes `EBREAK`; wait for `halted`, check the signature and
    register file against the Python reference. *End-to-end sequencing,
    redirect refill, cross-instruction RAW through rf.*
14. **Randomized co-simulation (capstone)** — N random *legal* instructions;
    compare core rf + memory against the reference after halting. Directed
    tests cover the corner/halt cases the generator avoids.

### Config-specific
- **`b_` (`ENABLE_SUBWORD=0`)** — `LB/LH/LBU/LHU/SB/SH` halt as illegal;
  `LW`/`SW` still function.
- **`c_` (`MEM_CONFIG="RAM_ONLY"`)** — a store to the code region is **legal**
  (no region fault), plus a basic sanity program.

## cocotb rules & exit criterion

Per-test clock + env restart (no module-level `_clock_started` guard);
unconditional trailing `await` after any `try/except` assertion. **Exit
criterion for the build-module workflow: the suite _runs cleanly_** (no
simulator/teardown error) and pass/fail is reported. Root-causing failures is
the separate verify-module workflow.
