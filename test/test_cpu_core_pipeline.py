# cocotb suite for cpu_core.v — PIPELINED (4-stage IF/ID/EX/WB) RV32E core.
# Tracks docs/verification/cpu_core.md "PIPELINED variant".
#
# Structure:
#   * The whole behavioral environment (PrefetchModel, LsqModel, env timing,
#     encoders, RV32E reference) is DUT-agnostic and imported from
#     test_cpu_core.py, along with the *carried-over* ISA / halt / config /
#     integration / randomized suite — those functions boot the default config
#     and check final rf/memory state, so they rerun verbatim against the
#     PIPELINED DUT (the toplevel here is cpu_core_pipeline_tb, and Bus.reg is
#     branch-agnostic across g_multicycle / g_pipelined).
#   * The tests defined *below* are new and specific to the pipeline: the
#     forwarding path, the x0 guard, load-use, wrong-path squash, throughput,
#     and precise-halt ordering.
#
# Repo cocotb rules: clock + env restarted per test (via boot()); every test
# ends with an unconditional trailing await.

import cocotb
from cocotb.triggers import RisingEdge, ReadOnly, ClockCycles

from test_cpu_core import (
    MASK32, prog, _load_imm, LsqModel,
    addi, lui, rop, sw, lw, branch, jalr, ebreak, enc_r, OP,
    boot, run_case, to_halt, pulse_reset,
    # --- carried-over suite: reruns against the PIPELINED DUT ---
    test_alu_reg, test_alu_imm, test_lui_auipc, test_loads, test_stores,
    test_branches, test_jal_jalr, test_fence,
    test_halt_illegal, test_halt_ecall_ebreak, test_halt_misaligned_mem,
    test_halt_region, test_halt_misaligned_ctrl, test_halt_exec_peripheral,
    test_two_step_drain, test_queue_full_stall, test_load_latency,
    test_fetch_stall, test_integration_loop, test_random_straightline,
    test_subword_disabled, test_ram_only_store_code,
)


# ===========================================================================
# Pipeline-specific: forwarding
# ===========================================================================
@cocotb.test()
async def test_forwarding_distances(dut):
    """RAW at distance 1 (EX/WB->EX forward), 2 (rf bypass), 3 (committed),
    both operands, and a dependent chain that forwards every cycle."""
    dut._log.info("=== Forwarding: distances 1/2/3 + chain ===")
    b, pf, lsq = await boot(dut)
    NOP = addi(0, 0, 0)

    # distance-1, both operands read the just-produced x1
    assert await run_case(dut, b, pf, lsq, prog([addi(1, 0, 5), rop("add", 2, 1, 1), ebreak()]))
    assert b.reg(2) == 10, f"dist-1 both ops: x2={b.reg(2)}"

    # distance-1 on rs2 only (x0 + x1)
    assert await run_case(dut, b, pf, lsq, prog([addi(1, 0, 6), rop("add", 2, 0, 1), ebreak()]))
    assert b.reg(2) == 6, f"dist-1 rs2: x2={b.reg(2)}"

    # distance-2: one instruction between producer and consumer (rf write-through)
    assert await run_case(dut, b, pf, lsq, prog([addi(1, 0, 5), NOP, addi(2, 1, 3), ebreak()]))
    assert b.reg(2) == 8, f"dist-2: x2={b.reg(2)}"

    # distance-3: fully committed to regs
    assert await run_case(dut, b, pf, lsq, prog([addi(1, 0, 5), NOP, NOP, addi(2, 1, 3), ebreak()]))
    assert b.reg(2) == 8, f"dist-3: x2={b.reg(2)}"

    # dependent chain: each step forwards the previous result
    assert await run_case(dut, b, pf, lsq,
                          prog([addi(1, 0, 1), addi(1, 1, 1), addi(1, 1, 1), addi(1, 1, 1), ebreak()]))
    assert b.reg(1) == 4, f"chain: x1={b.reg(1)}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_forward_x0_guard(dut):
    """A write targeting x0 must never forward: reading x0 always yields 0."""
    dut._log.info("=== Forwarding: x0 write-enable guard ===")
    b, pf, lsq = await boot(dut)
    # addi x0,x1,5 computes 10 but rd==x0 => must not write/forward.
    insns = [addi(1, 0, 5), addi(0, 1, 5), rop("add", 2, 0, 0), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns))
    assert b.reg(2) == 0, f"x0 forward leaked: x2={b.reg(2)} (want 0)"
    assert b.reg(1) == 5
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_forward_consumers(dut):
    """Forwarding into every consumer port: store data, store base, load base,
    branch compare operand, JALR base."""
    dut._log.info("=== Forwarding: store/load/branch/jalr consumers ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    BASE = 0x4000_0000

    # store DATA forwarded (x3 produced immediately before the SW)
    dmem.clear()
    assert await run_case(dut, b, pf, lsq,
                          prog([lui(1, 0x40000), addi(3, 0, 0xAB), sw(3, 1, 0), ebreak()]))
    assert lsq._read(BASE, 2) == 0xAB, f"store-data fwd: mem=0x{lsq._read(BASE,2):x}"

    # store BASE forwarded (x1 base produced immediately before the SW)
    dmem.clear()
    assert await run_case(dut, b, pf, lsq,
                          prog([addi(3, 0, 0xAB), lui(1, 0x40000), sw(3, 1, 0), ebreak()]))
    assert lsq._read(BASE, 2) == 0xAB, f"store-base fwd: mem=0x{lsq._read(BASE,2):x}"

    # load BASE forwarded (x1 base produced immediately before the LW)
    dmem.clear()
    lsq._write(BASE + 0x10, 2, 0xCAFE)
    assert await run_case(dut, b, pf, lsq, prog([lui(1, 0x40000), lw(2, 1, 0x10), ebreak()]))
    assert b.reg(2) == 0xCAFE, f"load-base fwd: x2=0x{b.reg(2):x}"

    # branch compare operand forwarded (x2 == x1 => BNE not taken => x9=1)
    insns = [addi(1, 0, 5), addi(2, 0, 5),
             branch(0x1, 1, 2, 12),   # bne x1,x2,+12 (to the taken target)
             addi(9, 0, 1), ebreak(),  # fall-through (not taken)
             addi(9, 0, 2), ebreak()]  # taken target
    assert await run_case(dut, b, pf, lsq, prog(insns))
    assert b.reg(9) == 1, f"branch-operand fwd: x9={b.reg(9)} (want 1, not-taken)"

    # JALR base forwarded (x1 base produced immediately before the JALR)
    insns = [addi(1, 0, 12), jalr(0, 1, 0),
             addi(9, 0, 0xBAD), addi(9, 0, 0x60D), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns))
    assert b.reg(9) == 0x60D, f"jalr-base fwd: x9=0x{b.reg(9):x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_load_use_forward(dut):
    """A load result is forwarded to the immediately-following consumer once the
    load's own EX data-wait resolves — across several load latencies."""
    dut._log.info("=== Load-use: loaded value forwarded to next instr ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    BASE = 0x4000_0000
    for lat in (1, 4, 12):
        dmem.clear()
        lsq._write(BASE, 2, 0x100)
        lsq.load_latency = lat
        insns = [lui(1, 0x40000), lw(2, 1, 0), rop("add", 3, 2, 2), ebreak()]
        assert await run_case(dut, b, pf, lsq, prog(insns)), f"no halt (lat={lat})"
        assert b.reg(3) == 0x200, f"lat={lat}: x3=0x{b.reg(3):x} (want 0x200)"
        assert lsq.load_responses == 1, f"lat={lat}: load answered {lsq.load_responses}x"
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# Pipeline-specific: control (flush / throughput / precise halt)
# ===========================================================================
@cocotb.test()
async def test_wrong_path_squash(dut):
    """A taken branch squashes BOTH younger slots (ID + IF): the two wrong-path
    successors must not retire — no register write and no spurious store."""
    dut._log.info("=== Wrong-path squash on taken branch ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    # pc0 lui base; pc4 beq x0,x0,+16 (taken -> pc20); pc8/pc12 poison; pc20 target.
    insns = [
        lui(1, 0x40000),          # 0  base for the poison store
        branch(0x0, 0, 0, 16),    # 4  beq x0,x0 -> pc20 (taken)
        addi(9, 0, 0xBAD),        # 8  poison1 (squash)
        sw(9, 1, 0),              # 12 poison2 store (must NOT post)
        ebreak(),                 # 16 (skipped)
        addi(9, 0, 0x60D),        # 20 branch target
        ebreak(),                 # 24
    ]
    dmem.clear()
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert b.reg(9) == 0x60D, f"poison1 retired: x9=0x{b.reg(9):x}"
    assert not dmem, f"poison store posted: dmem={dmem}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_throughput_cpi(dut):
    """Straight-line independent ALU ops retire ~1/cycle (CPI≈1) — far faster
    than the multicycle core's ~4-5 cycles/instr. Counts retire pulses."""
    dut._log.info("=== Throughput: CPI≈1 on straight-line code ===")
    b, pf, lsq = await boot(dut)
    K = 10
    insns = [addi(i, 0, i) for i in range(1, K + 1)] + [ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)

    retires = cycles = 0
    for _ in range(200):
        await ReadOnly()
        retires += int(b.retire.value)
        done = int(b.halted.value)
        await RisingEdge(dut.clk)
        cycles += 1
        if done:
            break
    for i in range(1, K + 1):
        assert b.reg(i) == i, f"x{i}={b.reg(i)}"
    assert retires == K, f"retired {retires} instrs (want {K})"
    # steady state is 1/cycle; allow a few for pipe fill + halt drain.
    assert cycles <= K + 10, f"took {cycles} cycles for {K} instrs (not pipelining?)"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_precise_halt_ordering(dut):
    """On a halt in EX: the older instruction (in WB) retires, the faulting one
    writes nothing, and the younger instruction (in ID) is squashed."""
    dut._log.info("=== Precise halt: older retires, faulting + younger do not ===")
    b, pf, lsq = await boot(dut)
    illegal = enc_r(OP, 0x0, 0x01, 3, 1, 2)   # MUL (M-ext) -> illegal
    insns = [addi(1, 0, 7), illegal, addi(2, 0, 9), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert int(b.halt.value) == 1, "halt not asserted"
    assert b.reg(1) == 7, f"older instr lost: x1={b.reg(1)}"
    assert b.reg(2) == 0, f"younger instr retired past halt: x2={b.reg(2)}"
    assert b.reg(3) == 0, f"illegal instr wrote rd: x3={b.reg(3)}"
    await ClockCycles(dut.clk, 1)
