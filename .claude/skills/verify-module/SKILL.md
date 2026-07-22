---
name: verify-module
description: Root-causes failing verification for one module, one failure at a time, until its test suite passes. Only run when the user explicitly invokes it for a specific module whose verification already exists and runs (via build-module) but doesn't fully pass yet — not for writing new verification scenarios from scratch.
---

This picks up where `build-module` leaves off: that skill's exit criteria is verification code that *runs*, not that it *passes*. This skill drives it the rest of the way to passing, one failure at a time, with an explicit sign-off on each root cause before any fix is written — this is where a lot of the real architecture/verification learning in this project happens, so don't compress it into a batch.

## Steps

1. **Run the module's verification suite** (`make -B test_<module>`) and collect the current list of failing tests/scenarios. Don't paste the raw make/compile/cocotb log into context — read `test/results.xml` (JUnit) or the cocotb summary table at the end of the run and report just the pass/fail counts and the names of any failures.
   - **If everything already passes, stop here.** Skip straight to the exit-criteria step below — do not run steps 2–7 "just in case." A clean run on the first try means there's nothing to root-cause.

2. **Pick one failing test** (or a tight cluster of failures with an obviously shared symptom — same signal, same corner case) to investigate next. Never batch unrelated failures together. Note the exact cocotb test name(s) — you'll need them in step 6.

3. **Investigate without assuming which side is wrong.** Read waveforms/logs, trace signal values, and form a root-cause hypothesis. The bug is equally likely to be in the RTL (`src/`) or in the verification model/testbench (`test/`) — treat both as suspects until the evidence points one way.
   - For cycle-relationship questions — a strobe/pulse vs. a bus access landing a cycle late, "which cycle did this register actually flip", NBA/edge-sampling races (the recurring failure family in this repo) — get **ground truth from the waveform** rather than reasoning about cocotb scheduling in the abstract. Use `test/tools/vcd_trace.py` to print the relevant signals sampled at each clock edge: first regenerate a real VCD with `make -B test_<module> FST=` (the default dump is FST despite the `.vcd` name), then `python tools/vcd_trace.py waves/<module>_tb.vcd --list` to find hierarchical names and `--clk <clk> --signals <globs> --window START_NS END_NS` to trace the failing window. A tb probe wire (`wire dbg_x = uut.sub.internal;`) exposes internal signals to both the trace and the test. The evidence you paste into step 4 should be an excerpt of that per-edge table, not a prose description of what you think happened.

4. **Present the hypothesis and evidence, then stop.** Show the user the specific evidence (waveform/log excerpts, signal values, the doc section it contradicts) and wait for explicit confirmation of the root cause before writing any fix. Do not implement a fix on a hypothesis the user hasn't confirmed.

5. **If the confirmed root cause traces back to a flaw in the agreed microarchitectural plan** (`docs/microarchitecture/<module_name>.md`), rather than just an implementation slip:
   - Stop before implementing anything.
   - Propose the corrected plan section to the user and get explicit re-confirmation on the revised plan — same bar as the original planning step in `build-module`.
   - Update the plan doc once agreed, before touching code.

6. **Implement the minimal, targeted fix** for the confirmed root cause — in `src/` or `test/`, whichever the diagnosis pointed to — following this repo's existing conventions (e.g. cocotb's trailing unconditional `await`, per-test clock restart; see `CLAUDE.md`). Confirm the fix by re-running **only the test(s) from step 2**, not the whole suite: `COCOTB_TESTCASE=<name1>,<name2> make -B test_<module>`. This is the inner-loop check — save the full-suite run for the very end (step 8).

7. **Repeat steps 2–6** for the next failing test, one at a time, until every test identified as failing in step 1 has a confirmed fix.

8. **Run the full verification suite once more** to confirm the accumulated fixes didn't regress anything else. If this surfaces a new failure, treat it as a new instance of step 2 (root-cause, confirm, fix, re-verify just that test) rather than assuming it's related to what you just fixed.

9. **Exit criteria: the most recent full-suite run (step 1 or step 8) is all-green.** Update the module's entry in the "verified modules" project memory to reflect it's now verified, and call out in your summary whether the microarchitecture or verification plan docs were revised along the way.

## Out of scope

- Writing new verification scenarios / expanding coverage from scratch is `build-module`'s verification-planning step, not this skill. If root-causing surfaces a real coverage gap (a scenario that should exist but wasn't planned), flag it to the user as a proposed addition rather than silently adding it.
- Switching verification approach/scale (e.g. cocotb → UVM) is a `build-module`-level decision, not something to change mid-debug here.
