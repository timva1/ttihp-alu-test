# cocotb suite for cpu_core.v — multi-cycle RV32E core.
# Tracks docs/verification/cpu_core.md (refines docs/architecture.md §2.2/§4.*).
#
# Environment: a behavioral prefetch FIFO (PrefetchModel) and a behavioral LSQ +
# data memory (LsqModel), driven by one `env` coroutine using the "sample the
# core's outputs pre-edge, apply the implied model update at the edge" scheme.
# Architectural results are checked via the internal register file
# (dut_<x>.g_multicycle.u_rf.regs[i]) and the LsqModel data memory.
#
# Repo cocotb rules: clock + env restarted per test (via boot()); every test
# ends with an unconditional trailing await.

import random
import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ReadOnly, ClockCycles

MASK32 = 0xFFFF_FFFF


def sgn(v):
    v &= MASK32
    return v - 0x1_0000_0000 if v & 0x8000_0000 else v


# ===========================================================================
# Instruction encoders
# ===========================================================================
OP, OPIMM, LOAD, STORE = 0x33, 0x13, 0x03, 0x23
BRANCH, JAL, JALR, LUI, AUIPC = 0x63, 0x6F, 0x67, 0x37, 0x17
SYSTEM, MISCMEM = 0x73, 0x0F


def enc_r(opcode, f3, f7, rd, rs1, rs2):
    return (f7 << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | opcode


def enc_i(opcode, f3, rd, rs1, imm):
    return ((imm & 0xFFF) << 20) | (rs1 << 15) | (f3 << 12) | (rd << 7) | opcode


def enc_s(opcode, f3, rs1, rs2, imm):
    imm &= 0xFFF
    return ((imm >> 5) << 25) | (rs2 << 20) | (rs1 << 15) | (f3 << 12) | ((imm & 0x1F) << 7) | opcode


def enc_b(opcode, f3, rs1, rs2, imm):
    imm &= 0x1FFF
    return (((imm >> 12) & 1) << 31) | (((imm >> 5) & 0x3F) << 25) | (rs2 << 20) | \
           (rs1 << 15) | (f3 << 12) | (((imm >> 1) & 0xF) << 8) | (((imm >> 11) & 1) << 7) | opcode


def enc_u(opcode, rd, imm20):
    return ((imm20 & 0xFFFFF) << 12) | (rd << 7) | opcode


def enc_j(opcode, rd, imm):
    imm &= 0x1FFFFF
    return (((imm >> 20) & 1) << 31) | (((imm >> 1) & 0x3FF) << 21) | (((imm >> 11) & 1) << 20) | \
           (((imm >> 12) & 0xFF) << 12) | (rd << 7) | opcode


# named ALU register ops: (f3, f7)
_R = {"add": (0x0, 0x00), "sub": (0x0, 0x20), "sll": (0x1, 0x00), "slt": (0x2, 0x00),
      "sltu": (0x3, 0x00), "xor": (0x4, 0x00), "srl": (0x5, 0x00), "sra": (0x5, 0x20),
      "or": (0x6, 0x00), "and": (0x7, 0x00)}
_I = {"addi": 0x0, "slti": 0x2, "sltiu": 0x3, "xori": 0x4, "ori": 0x6, "andi": 0x7}


def rop(name, rd, rs1, rs2):
    f3, f7 = _R[name]
    return enc_r(OP, f3, f7, rd, rs1, rs2)


def iop(name, rd, rs1, imm):
    return enc_i(OPIMM, _I[name], rd, rs1, imm)


def slli(rd, rs1, sh): return enc_i(OPIMM, 0x1, rd, rs1, sh & 0x1F)
def srli(rd, rs1, sh): return enc_i(OPIMM, 0x5, rd, rs1, sh & 0x1F)
def srai(rd, rs1, sh): return enc_i(OPIMM, 0x5, rd, rs1, (0x20 << 5) | (sh & 0x1F))
def addi(rd, rs1, imm): return iop("addi", rd, rs1, imm)
def lui(rd, imm20): return enc_u(LUI, rd, imm20)
def auipc(rd, imm20): return enc_u(AUIPC, rd, imm20)
def lw(rd, rs1, imm): return enc_i(LOAD, 0x2, rd, rs1, imm)
def lb(rd, rs1, imm): return enc_i(LOAD, 0x0, rd, rs1, imm)
def lh(rd, rs1, imm): return enc_i(LOAD, 0x1, rd, rs1, imm)
def lbu(rd, rs1, imm): return enc_i(LOAD, 0x4, rd, rs1, imm)
def lhu(rd, rs1, imm): return enc_i(LOAD, 0x5, rd, rs1, imm)
def sw(rs2, rs1, imm): return enc_s(STORE, 0x2, rs1, rs2, imm)
def sb(rs2, rs1, imm): return enc_s(STORE, 0x0, rs1, rs2, imm)
def sh(rs2, rs1, imm): return enc_s(STORE, 0x1, rs1, rs2, imm)
def branch(f3, rs1, rs2, imm): return enc_b(BRANCH, f3, rs1, rs2, imm)
def jal(rd, imm): return enc_j(JAL, rd, imm)
def jalr(rd, rs1, imm): return enc_i(JALR, 0x0, rd, rs1, imm)
def ecall(): return 0x00000073
def ebreak(): return 0x00100073
def fence(): return 0x0000000F


def prog(insns, base=0):
    return {(base + 4 * i) & MASK32: w for i, w in enumerate(insns)}


# ===========================================================================
# Behavioral environment
# ===========================================================================
class Bus:
    """Prefix-based accessor onto one DUT of the multi-DUT tb."""
    def __init__(self, dut, pfx, inst):
        object.__setattr__(self, "dut", dut)
        object.__setattr__(self, "pfx", pfx)
        object.__setattr__(self, "inst", inst)

    def __getattr__(self, name):
        return getattr(self.dut, f"{self.pfx}{name}")

    def reg(self, i):
        # Peek the internal rf. The generate label differs by CORE_ARCH
        # (g_multicycle vs g_pipelined), so try both — lets the pipelined suite
        # (test_cpu_core_pipeline.py) reuse this Bus and the carried-over tests.
        core = getattr(self.dut, self.inst)
        try:
            g = core.g_multicycle
        except Exception:
            g = core.g_pipelined
        return int(g.u_rf.regs[i].value)


class PrefetchModel:
    def __init__(self, imem, reset_pc=0, initial_delay=0):
        self.imem = imem
        self.pc = reset_pc
        self.reset_pc = reset_pc
        self.delay = initial_delay
        self.initial_delay = initial_delay

    def reload(self, imem, reset_pc=0):
        self.imem = imem
        self.pc = reset_pc
        self.delay = self.initial_delay

    def drive(self, b):
        if self.delay == 0 and self.pc in self.imem:
            b.instr_valid.value = 1
            b.instr.value = self.imem[self.pc]
            b.instr_pc.value = self.pc
        else:
            b.instr_valid.value = 0
            b.instr.value = 0
            b.instr_pc.value = 0

    def update(self, s):
        if s["redirect_valid"]:
            self.pc = s["redirect_pc"]
            self.delay = self.initial_delay
        elif s["instr_ready"]:
            self.pc = (self.pc + 4) & MASK32
            self.delay = self.initial_delay
        elif self.delay > 0:
            self.delay -= 1


class LsqModel:
    """Behavioral LSQ + byte-addressable data memory.

    Posted stores land in an in-order FIFO that drains after `store_latency`;
    a load answers only once the FIFO is empty (program-order memory) and after
    `load_latency`. `stall` withholds enq_ready to model a full queue.
    """
    def __init__(self, dmem=None, depth=8, store_latency=1, load_latency=1, stall=0):
        self.dmem = dmem if dmem is not None else {}
        self.depth = depth
        self.store_latency = store_latency
        self.load_latency = load_latency
        self._reset_state(stall)

    def _reset_state(self, stall=0):
        self.fifo = []
        self.sdt = 0
        self.stall = stall
        self.load_active = False   # a load is "outstanding" (mirrors lsq.v)
        self.load_fired = False    # a response fired last update -> clear next
        self.ldt = 0
        self.load_addr = 0
        self.load_size = 0
        self.load_responses = 0
        # Start enq_ready low when modelling a full queue so the first store is
        # actually held (otherwise it is accepted before the stall engages).
        self.out = {"enq_ready": 0 if stall > 0 else 1,
                    "load_resp_valid": 0, "load_resp_rdata": 0, "lsq_empty": 1}

    def reset(self, stall=0):
        self._reset_state(stall)

    def _write(self, addr, size, data):
        for k in range(1 << size):
            self.dmem[(addr + k) & MASK32] = (data >> (8 * k)) & 0xFF

    def _read(self, addr, size):
        v = 0
        for k in range(1 << size):
            v |= self.dmem.get((addr + k) & MASK32, 0) << (8 * k)
        return v

    def drive(self, b):
        b.enq_ready.value = self.out["enq_ready"]
        b.load_resp_valid.value = self.out["load_resp_valid"]
        b.load_resp_rdata.value = self.out["load_resp_rdata"]
        b.lsq_empty.value = self.out["lsq_empty"]

    def update(self, s):
        ready = self.out["enq_ready"]
        # store accept (mem_accept) using the enq_ready currently in effect
        if s["enq_valid"] and s["enq_we"] and ready:
            if not self.fifo:
                self.sdt = self.store_latency
            self.fifo.append((s["enq_addr"], s["enq_size"], s["enq_wdata"]))
        # store drain (in order)
        if self.fifo:
            if self.sdt > 0:
                self.sdt -= 1
            else:
                a, sz, d = self.fifo.pop(0)
                self._write(a, sz, d)
                self.sdt = self.store_latency if self.fifo else 0
        # load handling: mirror lsq.v's one-cycle-cleared `outstanding` flag
        # (lsq.v:232,280-285) so back-to-back loads — continuous enq_valid, as
        # the pipeline issues them, with no gap to re-arm on — each get a fresh
        # response. A load waits for older stores to drain first (fifo empty).
        lrv, lrd = 0, 0
        # Delayed clear: a response fired last update, so the load's `outstanding`
        # ends now (like `outstanding <= 0` on d_rsp_valid). The core still
        # presents the just-answered load this one extra cycle (the model samples
        # enq_* a cycle late), so `just_cleared` also suppresses re-issuing it.
        just_cleared = self.load_fired
        if self.load_fired:
            self.load_active = False
            self.load_fired = False
        if s["enq_valid"] and not s["enq_we"] and not self.fifo and not just_cleared:
            if not self.load_active:
                self.load_active = True          # a new load goes outstanding
                self.ldt = self.load_latency
                self.load_addr = s["enq_addr"]
                self.load_size = s["enq_size"]
            elif self.ldt > 0:
                self.ldt -= 1
            if self.load_active and self.ldt == 0:
                lrv = 1
                lrd = self._read(self.load_addr, self.load_size)
                self.load_responses += 1
                self.load_fired = True           # one-cycle pulse; cleared next update
        # enq_ready for next cycle (stall models a full queue). Hold enq_ready
        # low for the whole stall window — including idle cycles before the
        # store arrives — and count it down only while a store is presented.
        if self.stall > 0:
            if s["enq_valid"] and s["enq_we"]:
                self.stall -= 1
            nready = 0
        else:
            nready = 1 if len(self.fifo) < self.depth else 0
        self.out = {"enq_ready": nready, "load_resp_valid": lrv,
                    "load_resp_rdata": lrd, "lsq_empty": 1 if not self.fifo else 0}


def sample(b):
    return {
        "rst_n": int(b.dut.rst_n.value),
        "instr_ready": int(b.instr_ready.value),
        "redirect_valid": int(b.redirect_valid.value),
        "redirect_pc": int(b.redirect_pc.value),
        "halt": int(b.halt.value),
        "halted": int(b.halted.value),
        "enq_valid": int(b.enq_valid.value),
        "enq_we": int(b.enq_we.value),
        "enq_size": int(b.enq_size.value),
        "enq_addr": int(b.enq_addr.value),
        "enq_wdata": int(b.enq_wdata.value),
    }


async def env(b, pf, lsq):
    pf.drive(b)
    lsq.drive(b)
    while True:
        await ReadOnly()
        s = sample(b)
        await RisingEdge(b.dut.clk)
        # While reset was asserted this cycle the core latches nothing (async
        # reset holds state=FETCH); don't let a spurious combinational
        # instr_ready advance the models.
        if s["rst_n"]:
            pf.update(s)
            lsq.update(s)
        pf.drive(b)
        lsq.drive(b)


def idle_all(dut):
    for p in ("a_", "b_", "c_"):
        getattr(dut, f"{p}instr_valid").value = 0
        getattr(dut, f"{p}instr").value = 0
        getattr(dut, f"{p}instr_pc").value = 0
        getattr(dut, f"{p}enq_ready").value = 0
        getattr(dut, f"{p}load_resp_valid").value = 0
        getattr(dut, f"{p}load_resp_rdata").value = 0
        getattr(dut, f"{p}lsq_empty").value = 1


async def pulse_reset(dut):
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)


async def boot(dut, pfx="a_", inst="dut_a", imem=None, dmem=None, **lsqkw):
    """Start clock + env for a config and hold reset once. One per test."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    idle_all(dut)
    b = Bus(dut, pfx, inst)
    pf = PrefetchModel(imem or {}, reset_pc=lsqkw.pop("reset_pc", 0),
                       initial_delay=lsqkw.pop("initial_delay", 0))
    lsq = LsqModel(dmem, **lsqkw)
    cocotb.start_soon(env(b, pf, lsq))
    await pulse_reset(dut)
    return b, pf, lsq


async def to_halt(dut, b, maxc=800):
    for _ in range(maxc):
        await RisingEdge(dut.clk)
        if int(b.halted.value):
            return True
    return False


async def run_case(dut, b, pf, lsq, imem):
    """Reload a fresh program, reset the core + models, run to halt."""
    pf.reload(imem)
    lsq.reset()
    await pulse_reset(dut)
    return await to_halt(dut, b)


# ===========================================================================
# Directed tests (baseline config a_)
# ===========================================================================
@cocotb.test()
async def test_alu_reg(dut):
    dut._log.info("=== ALU register ops ===")
    b, pf, lsq = await boot(dut)
    # seed x1=0x12345678, x2=0x0000000F via lui/addi
    seed = [lui(1, 0x12345), addi(1, 1, 0x678), addi(2, 0, 0xF)]
    checks = [
        ("add", 3, 1, 2, (0x12345678 + 0xF) & MASK32),
        ("sub", 4, 1, 2, (0x12345678 - 0xF) & MASK32),
        ("and", 5, 1, 2, 0x12345678 & 0xF),
        ("or", 6, 1, 2, 0x12345678 | 0xF),
        ("xor", 7, 1, 2, 0x12345678 ^ 0xF),
        ("sll", 8, 1, 2, (0x12345678 << 0xF) & MASK32),
        ("srl", 9, 1, 2, (0x12345678 & MASK32) >> 0xF),
        ("slt", 10, 2, 1, 1 if sgn(0xF) < sgn(0x12345678) else 0),
        ("sltu", 11, 2, 1, 1 if 0xF < 0x12345678 else 0),
    ]
    insns = seed + [rop(n, rd, a, c) for (n, rd, a, c, _) in checks] + [ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    for (_, rd, _, _, exp) in checks:
        assert b.reg(rd) == exp, f"x{rd}=0x{b.reg(rd):08x} exp 0x{exp:08x}"
    # sra with a negative value
    v = 0xFFFFFF00
    insns = _load_imm(1, v) + [addi(2, 0, 4), rop("sra", 3, 1, 2), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (sra)"
    assert b.reg(3) == _alu("sra", v, 4), f"sra x3=0x{b.reg(3):08x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_alu_imm(dut):
    dut._log.info("=== ALU immediate ops ===")
    b, pf, lsq = await boot(dut)
    insns = [
        addi(1, 0, 100),
        iop("addi", 2, 1, -30),           # 70
        iop("ori", 3, 1, 0x0F),           # 100 | 0x0F
        iop("andi", 4, 1, 0x0F),          # 100 & 0x0F
        iop("xori", 5, 1, -1 & 0xFFF),    # ~100 (xori with -1 => bitwise not)
        iop("slti", 6, 1, 50),            # 100 < 50 signed -> 0
        iop("sltiu", 7, 1, 200),          # 100 < 200 -> 1
        slli(8, 1, 4),                    # 100 << 4
        srli(9, 1, 2),                    # 100 >> 2
        ebreak(),
    ]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert b.reg(2) == 70
    assert b.reg(3) == (100 | 0x0F)
    assert b.reg(4) == (100 & 0x0F)
    assert b.reg(5) == (~100 & MASK32)
    assert b.reg(6) == 0
    assert b.reg(7) == 1
    assert b.reg(8) == (100 << 4)
    assert b.reg(9) == (100 >> 2)
    # SRAI vs SRLI on a negative value
    insns = [lui(1, 0x80000), srai(2, 1, 4), srli(3, 1, 4), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (srai)"
    assert b.reg(2) == ((sgn(0x80000000) >> 4) & MASK32), f"srai x2=0x{b.reg(2):08x}"
    assert b.reg(3) == (0x80000000 >> 4), f"srli x3=0x{b.reg(3):08x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_lui_auipc(dut):
    dut._log.info("=== LUI / AUIPC ===")
    b, pf, lsq = await boot(dut)
    # lui at pc0, auipc at pc4 (x2 = 4 + 0x1000)
    insns = [lui(1, 0xABCDE), auipc(2, 0x1), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert b.reg(1) == 0xABCDE000, f"lui x1=0x{b.reg(1):08x}"
    assert b.reg(2) == (4 + 0x1000), f"auipc x2=0x{b.reg(2):08x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_loads(dut):
    dut._log.info("=== Loads (word + subword) ===")
    dmem = {}
    lsqm = LsqModel(dmem)
    lsqm._write(0x4000_0000, 2, 0xDEADBEEF)   # word
    lsqm._write(0x4000_0010, 0, 0x80)         # byte 0x80 (sign test)
    lsqm._write(0x4000_0014, 1, 0x8001)       # half 0x8001 (sign test)
    b, pf, lsq = await boot(dut, dmem=dmem)
    base = 0x4000_0000
    insns = [
        lui(1, 0x40000),          # x1 = 0x4000_0000
        lw(2, 1, 0x00),           # 0xDEADBEEF
        lb(3, 1, 0x10),           # 0x80 -> 0xFFFFFF80
        lbu(4, 1, 0x10),          # 0x80 -> 0x00000080
        lh(5, 1, 0x14),           # 0x8001 -> 0xFFFF8001
        lhu(6, 1, 0x14),          # 0x8001 -> 0x00008001
        ebreak(),
    ]
    assert base == 0x4000_0000
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert b.reg(2) == 0xDEADBEEF, f"lw x2=0x{b.reg(2):08x}"
    assert b.reg(3) == 0xFFFFFF80, f"lb x3=0x{b.reg(3):08x}"
    assert b.reg(4) == 0x00000080, f"lbu x4=0x{b.reg(4):08x}"
    assert b.reg(5) == 0xFFFF8001, f"lh x5=0x{b.reg(5):08x}"
    assert b.reg(6) == 0x00008001, f"lhu x6=0x{b.reg(6):08x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_stores(dut):
    dut._log.info("=== Stores (word + subword) ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    insns = [
        lui(1, 0x40000),
        lui(2, 0x12345), addi(2, 2, 0x678),   # x2 = 0x12345678
        sw(2, 1, 0x00),
        sb(2, 1, 0x10),                        # low byte 0x78
        sh(2, 1, 0x14),                        # low half 0x5678
        ebreak(),
    ]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt"
    assert lsq._read(0x4000_0000, 2) == 0x12345678, "sw"
    assert lsq._read(0x4000_0010, 0) == 0x78, "sb"
    assert lsq._read(0x4000_0014, 1) == 0x5678, "sh"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_branches(dut):
    dut._log.info("=== Branches (all six, taken + not-taken) ===")
    b, pf, lsq = await boot(dut)
    GOOD, BAD = 0x11, 0x22
    M = MASK32
    cases = [
        (0, 5, 5, True), (0, 5, 6, False),          # beq
        (1, 5, 6, True), (1, 5, 5, False),          # bne
        (4, -1 & M, 1, True), (4, 1, -1 & M, False),  # blt (signed)
        (5, 1, -1 & M, True), (5, -1 & M, 1, False),  # bge (signed)
        (6, 1, 2, True), (6, 2, 1, False),          # bltu
        (7, 2, 1, True), (7, 1, 2, False),          # bgeu
    ]
    for (f3, av, bv, taken) in cases:
        setup = _load_imm(1, av) + _load_imm(2, bv)
        branch_pc = 4 * len(setup)
        good_pc = branch_pc + 12       # skip fall-through addi + ebreak
        insns = setup + [
            branch(f3, 1, 2, good_pc - branch_pc),
            addi(5, 0, BAD),           # fall-through (not-taken lands here)
            ebreak(),
            addi(5, 0, GOOD),          # branch target (taken lands here)
            ebreak(),
        ]
        assert await run_case(dut, b, pf, lsq, prog(insns)), f"no halt f3={f3}"
        exp = GOOD if taken else BAD
        assert b.reg(5) == exp, f"f3={f3} av={av:#x} bv={bv:#x} taken={taken} x5=0x{b.reg(5):x}"
    await ClockCycles(dut.clk, 1)


def _load_imm(rd, val):
    """Instructions to materialize a 32-bit value into rd."""
    val &= MASK32
    if -2048 <= sgn(val) < 2048:
        return [addi(rd, 0, val & 0xFFF)]
    hi = (val + (1 << 11)) >> 12          # account for addi sign-extension
    lo = val - ((hi << 12) & MASK32)
    return [lui(rd, hi & 0xFFFFF), addi(rd, rd, lo & 0xFFF)]


@cocotb.test()
async def test_jal_jalr(dut):
    dut._log.info("=== JAL / JALR (link, bit-0 clear, odd not a halt) ===")
    b, pf, lsq = await boot(dut)
    GOOD = 0x11
    # JAL: link x1 = pc+4 = 4; jump over the BAD setter
    insns = [jal(1, 8), addi(5, 0, 0x22), addi(5, 0, GOOD), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (jal)"
    assert b.reg(1) == 4, f"jal link x1={b.reg(1)}"
    assert b.reg(5) == GOOD, f"jal skip x5=0x{b.reg(5):x}"
    # JALR to even target: x2=8, jalr x1,x2,0 at pc4 -> target 8, link=8
    insns = [addi(2, 0, 12), jalr(1, 2, 0), addi(5, 0, 0x22), addi(5, 0, GOOD), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (jalr)"
    assert b.reg(1) == 8, f"jalr link x1={b.reg(1)}"
    assert b.reg(5) == GOOD, f"jalr target x5=0x{b.reg(5):x}"
    # JALR to odd rs1+imm: x2=12, imm=1 -> 13 -> &~1 = 12 (NOT a halt)
    insns = [addi(2, 0, 12), jalr(1, 2, 1), addi(5, 0, 0x22), addi(5, 0, GOOD), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (jalr odd)"
    assert b.reg(5) == GOOD, f"jalr odd target x5=0x{b.reg(5):x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_fence(dut):
    dut._log.info("=== FENCE (NOP bubble) ===")
    b, pf, lsq = await boot(dut)
    insns = [addi(1, 0, 7), fence(), addi(2, 1, 1), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
    assert b.reg(1) == 7 and b.reg(2) == 8, f"x1={b.reg(1)} x2={b.reg(2)}"
    await ClockCycles(dut.clk, 1)


# ---------------------------------------------------------------------------
# Halt causes
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_halt_illegal(dut):
    dut._log.info("=== Halt: illegal encodings ===")
    b, pf, lsq = await boot(dut)
    cases = {
        "bad_opcode": 0xFFFFFFFF,
        "m_ext": enc_r(OP, 0x0, 0x01, 3, 1, 2),      # MUL (funct7=0000001)
        "x16_ref": enc_r(OP, 0x0, 0x00, 16, 1, 2),   # rd=x16 under RV32E
    }
    for name, w in cases.items():
        insns = [addi(1, 0, 1), addi(2, 0, 2), w, ebreak()]
        assert await run_case(dut, b, pf, lsq, prog(insns)), f"no halt ({name})"
        assert int(b.halt.value) == 1, f"{name}: halt not asserted"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_halt_ecall_ebreak(dut):
    dut._log.info("=== Halt: ECALL / EBREAK ===")
    b, pf, lsq = await boot(dut)
    for w in (ecall(), ebreak()):
        insns = [addi(1, 0, 5), w, addi(1, 0, 9)]  # instr after must not execute
        assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt"
        assert b.reg(1) == 5, f"post-halt executed, x1={b.reg(1)}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_halt_misaligned_mem(dut):
    dut._log.info("=== Halt: misaligned load/store, access never posts ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    # misaligned SW to 0x4000_0002
    insns = [lui(1, 0x40000), addi(2, 0, 0x55), sw(2, 1, 0x02), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt"
    assert 0x4000_0002 not in dmem and 0x4000_0000 not in dmem, "faulting store posted!"
    # misaligned LW from 0x4000_0001
    insns = [lui(1, 0x40000), lw(2, 1, 0x01), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt (load)"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_halt_region(dut):
    dut._log.info("=== Halt: store to read-only code / reserved region ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    # store to code region (0x0000_0000) under FLASH_RAM -> region fault
    insns = [addi(1, 0, 0), addi(2, 0, 0x55), sw(2, 1, 0x40), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt (ro code)"
    assert not dmem, "faulting store to code region posted!"
    # any access to reserved region (0xC000_0000) -> fault
    insns = [lui(1, 0xC0000), lw(2, 1, 0), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt (reserved)"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_halt_misaligned_ctrl(dut):
    dut._log.info("=== Halt: misaligned control transfer (target[1]) ===")
    b, pf, lsq = await boot(dut)
    # JALR to x2=10 (0b1010, bit1 set) -> misaligned target halt
    insns = [addi(2, 0, 10), jalr(1, 2, 0), addi(5, 0, 0x11), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (jalr mis)"
    assert b.reg(5) != 0x11, "jumped despite misaligned target"
    assert int(b.halt.value) == 1
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_halt_exec_peripheral(dut):
    dut._log.info("=== Halt: execute-from-peripheral (target[31]) ===")
    b, pf, lsq = await boot(dut)
    # JALR to 0x8000_0000 (peripheral region) -> halt, no redirect
    insns = [lui(2, 0x80000), jalr(1, 2, 0), addi(5, 0, 0x11), ebreak()]
    assert await run_case(dut, b, pf, lsq, prog(insns)), "no halt (exec periph)"
    assert b.reg(5) != 0x11, "executed past peripheral jump"
    assert int(b.halt.value) == 1
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_two_step_drain(dut):
    dut._log.info("=== Two-step halt: fetch stops immediately, halted waits for drain ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem, store_latency=15)
    # store then EBREAK: store still draining when halt is raised
    insns = [lui(1, 0x40000), addi(2, 0, 0x5A), sw(2, 1, 0), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    halt_first = halted_first = -1
    for c in range(400):
        await RisingEdge(dut.clk)
        if halt_first < 0 and int(b.halt.value):
            halt_first = c
            assert int(b.lsq_empty.value) == 0, "store already drained at halt"
            assert int(b.halted.value) == 0, "halted asserted before drain"
        if int(b.halted.value):
            halted_first = c
            break
    assert 0 <= halt_first < halted_first, f"halt={halt_first} halted={halted_first}"
    assert lsq._read(0x4000_0000, 2) == 0x5A, "store lost on halt drain"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_queue_full_stall(dut):
    dut._log.info("=== Queue-full stall: core holds in MEM until room ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem, stall=8)
    insns = [lui(1, 0x40000), addi(2, 0, 0x33), sw(2, 1, 0), addi(9, 0, 0x77), ebreak()]
    pf.reload(prog(insns)); lsq.reset(stall=8); await pulse_reset(dut)
    # count cycles the store is held (enq_valid & enq_we while not accepted)
    held = 0
    done = False
    for _ in range(400):
        await ReadOnly()
        if int(b.enq_valid.value) and int(b.enq_we.value) and not int(b.enq_ready.value):
            held += 1
        hd = int(b.halted.value)
        await RisingEdge(dut.clk)
        if hd:
            done = True
            break
    assert done, "no halt"
    assert held >= 6, f"store not stalled (held={held})"
    assert lsq._read(0x4000_0000, 2) == 0x33 and b.reg(9) == 0x77
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_load_latency(dut):
    dut._log.info("=== Load latency: core waits, load issued once ===")
    dmem = {}
    lsqm_seed = LsqModel(dmem)
    lsqm_seed._write(0x4000_0020, 2, 0xCAFEF00D)
    b, pf, lsq = await boot(dut, dmem=dmem, load_latency=10)
    insns = [lui(1, 0x40000), lw(2, 1, 0x20), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt"
    assert b.reg(2) == 0xCAFEF00D, f"x2=0x{b.reg(2):08x}"
    assert lsq.load_responses == 1, f"load answered {lsq.load_responses} times"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_fetch_stall(dut):
    dut._log.info("=== FETCH stall: core waits for instr_valid ===")
    b, pf, lsq = await boot(dut, initial_delay=6)
    insns = [addi(1, 0, 3), addi(2, 1, 4), ebreak()]
    pf.reload(prog(insns)); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt"
    assert b.reg(1) == 3 and b.reg(2) == 7
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_integration_loop(dut):
    dut._log.info("=== Integration: sum 1..N loop + store signature ===")
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    N = 10
    # x1=sum(0), x2=i(1), x3=N+1 ; loop: bge x2,x3 -> end; add x1,x1,x2; addi x2,x2,1; jal loop
    # then store x1 to 0x4000_0000, ebreak.
    P = 0
    L = {}
    insns = [
        addi(1, 0, 0),          # 0  x1=0
        addi(2, 0, 1),          # 4  x2=1
        addi(3, 0, N + 1),      # 8  x3=N+1
        # loop @12:
        branch(5, 2, 3, 16),    # 12 bge x2,x3 -> +16 (to store @28)
        rop("add", 1, 1, 2),    # 16 x1+=x2
        addi(2, 2, 1),          # 20 x2++
        jal(0, -12 & 0x1FFFFF),  # 24 jump back to loop @12
        # store @28:
        lui(4, 0x40000),        # 28 x4=base
        sw(1, 4, 0),            # 32 store sum
        ebreak(),               # 36
    ]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b, maxc=2000), "no halt (loop)"
    exp = N * (N + 1) // 2
    assert b.reg(1) == exp, f"sum x1={b.reg(1)} exp {exp}"
    assert lsq._read(0x4000_0000, 2) == exp, f"signature={lsq._read(0x4000_0000,2)}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_random_straightline(dut):
    dut._log.info("=== Randomized straight-line co-simulation ===")
    random.seed(0xC0FFEE)
    dmem = {}
    b, pf, lsq = await boot(dut, dmem=dmem)
    BASE = 0x4000_0000
    SCRATCH = 13                      # reserved for address materialization (x13-x15 unused)
    for trial in range(6):
        regs = [0] * 16
        mem = {}                      # shadow word memory: index -> value
        dmem.clear()                  # keep DUT memory in step with the fresh shadow
        insns = []
        for _ in range(30):
            k = random.random()
            rd = random.randint(1, 12)
            rs1 = random.randint(0, 12)
            rs2 = random.randint(0, 12)
            if k < 0.45:              # ALU reg
                name = random.choice(list(_R))
                insns.append(rop(name, rd, rs1, rs2))
                regs[rd] = _alu(name, regs[rs1], regs[rs2])
            elif k < 0.75:            # ALU imm
                name = random.choice(list(_I))
                imm = random.randint(-2048, 2047)
                insns.append(iop(name, rd, rs1, imm))
                regs[rd] = _alu(_iname(name), regs[rs1], imm & MASK32)
            elif k < 0.88:            # SW to a small aligned window
                idx = random.randint(0, 7)
                insns += _load_imm(SCRATCH, BASE + 4 * idx)
                insns.append(sw(rs2, SCRATCH, 0))
                mem[idx] = regs[rs2]
            else:                     # LW from the window
                idx = random.randint(0, 7)
                insns += _load_imm(SCRATCH, BASE + 4 * idx)
                insns.append(lw(rd, SCRATCH, 0))
                regs[rd] = mem.get(idx, 0)
            regs[0] = 0
        insns.append(ebreak())
        pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
        assert await to_halt(dut, b, maxc=4000), f"trial {trial}: no halt"
        for i in range(1, SCRATCH):   # x13-x15 are bench scratch, not modelled
            assert b.reg(i) == (regs[i] & MASK32), \
                f"trial {trial} x{i}=0x{b.reg(i):08x} exp 0x{regs[i] & MASK32:08x}"
        for idx, val in mem.items():
            got = lsq._read(BASE + 4 * idx, 2)
            assert got == (val & MASK32), f"trial {trial} mem[{idx}]=0x{got:08x} exp 0x{val & MASK32:08x}"
    await ClockCycles(dut.clk, 1)


def _iname(name):
    return {"addi": "add", "slti": "slt", "sltiu": "sltu", "xori": "xor",
            "ori": "or", "andi": "and"}[name]


def _alu(name, a, b):
    a &= MASK32
    b &= MASK32
    if name == "add":  return (a + b) & MASK32
    if name == "sub":  return (a - b) & MASK32
    if name == "and":  return a & b
    if name == "or":   return a | b
    if name == "xor":  return a ^ b
    if name == "sll":  return (a << (b & 31)) & MASK32
    if name == "srl":  return a >> (b & 31)
    if name == "sra":  return (sgn(a) >> (b & 31)) & MASK32
    if name == "slt":  return 1 if sgn(a) < sgn(b) else 0
    if name == "sltu": return 1 if a < b else 0
    raise ValueError(name)


# ===========================================================================
# Config-specific tests
# ===========================================================================
@cocotb.test()
async def test_subword_disabled(dut):
    dut._log.info("=== ENABLE_SUBWORD=0 (config b_): subword halts, LW/SW work ===")
    dmem = {}
    lsqm = LsqModel(dmem); lsqm._write(0x4000_0000, 2, 0x1234ABCD)
    b, pf, lsq = await boot(dut, pfx="b_", inst="dut_b", dmem=dmem)
    # LB / SB must halt as illegal
    for w in (lb(2, 1, 0), sb(2, 1, 0)):
        insns = [lui(1, 0x40000), w, addi(5, 0, 0x11), ebreak()]
        pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
        assert await to_halt(dut, b), "no halt (subword)"
        assert b.reg(5) != 0x11, "executed past illegal subword op"
    # LW / SW still function
    insns = [lui(1, 0x40000), lw(2, 1, 0), addi(3, 2, 1), sw(3, 1, 4), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt (lw/sw)"
    assert b.reg(2) == 0x1234ABCD
    assert lsq._read(0x4000_0004, 2) == (0x1234ABCD + 1) & MASK32
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_ram_only_store_code(dut):
    dut._log.info("=== MEM_CONFIG=RAM_ONLY (config c_): store to code region is legal ===")
    dmem = {}
    b, pf, lsq = await boot(dut, pfx="c_", inst="dut_c", dmem=dmem)
    # store into the code region (0x0000_0100) — legal under RAM_ONLY, no halt
    insns = [addi(1, 0, 0x100), addi(2, 0, 0x5C), sw(2, 1, 0), addi(9, 0, 0x42), ebreak()]
    pf.reload(prog(insns)); lsq.reset(); await pulse_reset(dut)
    assert await to_halt(dut, b), "no halt"
    assert lsq._read(0x100, 2) == 0x5C, "store to code region under RAM_ONLY was dropped"
    assert b.reg(9) == 0x42, "core did not continue past the legal store"
    await ClockCycles(dut.clk, 1)
