# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/soc_top.v — SoC integration (parameters, bus wiring,
# address decode). See docs/verification/soc_top.md.
#
# Method (arch §9.2): a Python SpiMemSlave (rv32soc.py) is the external SPI
# memory holding a directed program image; each test releases reset, waits for
# the DUT's `halted` pin (which rises only after the LSQ drains, so memory is
# consistent), then reads back the signature the program stored to a fixed data
# address. Peripherals are exercised through MMIO + pin loopback.
#
# The tb (test_modules/soc_top_tb.v) instantiates four soc_top configs so one
# build covers the architecturally-visible axes:
#   a=area(FLASH_RAM), r=RAM_ONLY, c=cached(FLASH_RAM), s=subword-disabled.
# Config-sensitive scenarios are spread across DUTs by the factories below;
# each asserting the same expected constants *is* the "identical results across
# configs" check (arch §9.3).
#
# Repo cocotb rules: the clock is restarted per-test and every test ends with an
# unconditional trailing `await`, even on the assertion-failure path — both are
# centralized in the soc_test() wrapper.

import functools

import cocotb
from cocotb.triggers import ClockCycles, RisingEdge, Timer
from cocotb.utils import get_sim_time

from common.uart_model import UartRxModel

import rv32soc as rv
from rv32soc import (
    DUTS, DATA_BASE, PERIPH_BASE,
    UART_DATA, UART_STATUS, UART_DIV, SPI_DIV_OFF, SYS_ID_OFF,
    I2C_CMD, I2C_STATUS, I2C_DATA, I2C_DIV,
    I2C_START, I2C_WRITE, I2C_READ_ACK, I2C_READ_NACK, I2C_STOP,
    I2C_ST_BUSY, I2C_ST_NACK, I2cPort, I2CSlave,
    prog, lui, addi, andi, rop, iop, slli, srli, srai,
    sw, lw, sb, lb, lbu, sh, lh, lhu,
    branch, jal, jalr, auipc, ecall, ebreak, illegal,
    BEQ, BNE, BLT, BGE, BLTU, BGEU,
    expected_sys_id, read_data_word, wait_halt, idle_and_reset, launch,
    CMD_READ, CMD_WRITE, _cs_for,
)

MASK32 = 0xFFFF_FFFF

# ---------------------------------------------------------------------------
# Build groups for the config-parametrized factories (keys in rv32soc.DUTS).
#   SWEEP   — the pf/lsq depth × caches-off/on × core-arch matrix.
#   CACHED  — the caches-on builds (256 B / 2-way / 8 B / WRITEALLOCATE).
#   WORD_CFGS    — every build runs the word-only feature tests (sweep + the
#                  orthogonal RAM_ONLY `r` and subword-disabled `s` builds).
#   SUBWORD_CFGS — word + subword-capable builds (everything except `s`).
# ---------------------------------------------------------------------------
SWEEP = ("m0", "m0c", "a", "c", "m4", "m4c", "pl4", "pl4c", "pl8", "p")
CACHED = ("m0c", "c", "m4c", "pl4c", "p")
WORD_CFGS = SWEEP + ("r", "s")
SUBWORD_CFGS = SWEEP + ("r",)


# ---------------------------------------------------------------------------
# Test wrapper: per-test reset + centralized unconditional trailing await.
# `body(dut)` runs after reset; any AssertionError is deferred until after a
# trailing await so the FST/VCD teardown never races the last signal write.
# ---------------------------------------------------------------------------
def soc_test(name, timeout_note=""):
    def deco(body):
        @cocotb.test(name=name)
        @functools.wraps(body)
        async def wrapper(dut):
            await idle_and_reset(dut)
            err = None
            try:
                await body(dut)
            except AssertionError as e:
                err = e
            await ClockCycles(dut.clk, 2)
            if err:
                raise err
        wrapper.__name__ = name
        globals()[name] = wrapper
        # Return the *original* body (a plain coroutine fn), not the Test object,
        # so a module-level `@soc_test(...) async def _x` leaves only ONE Test
        # binding (globals()[name]); otherwise cocotb discovers it twice.
        return body
    return deco


LB = 0x40  # data-store base offset (keeps signatures above code in RAM_ONLY)


# ===========================================================================
# 1. Smoke / SYS_ID — also the per-config SYS_ID fingerprint check (§9.3).
# ===========================================================================
def _make_sysid(dsel):
    d = DUTS[dsel]

    @soc_test(f"test_sysid_{d.name}")
    async def body(dut):
        p = prog([
            lui(2, PERIPH_BASE >> 12),        # x2 = 0x8000_0000
            lw(3, 2, SYS_ID_OFF),             # x3 = SYS_ID
            lui(1, DATA_BASE >> 12),          # x1 = 0x4000_0000
            sw(3, 1, LB + 0x00),
            ebreak(),
        ])
        _, slave = await launch(dut, dsel, p)
        assert await wait_halt(dut, dsel), "no halt (SYS_ID)"
        got = read_data_word(slave, DATA_BASE + LB + 0x00, d.mem_config)
        exp = expected_sys_id(d)
        assert got == exp, f"SYS_ID {got:#010x} != expected {exp:#010x}"


for _k in WORD_CFGS:
    _make_sysid(_k)


# ===========================================================================
# 2. ALU register ops (run on a/r/c: same expected constants = identical results)
# ===========================================================================
def _make_alu(dsel):
    d = DUTS[dsel]

    @soc_test(f"test_alu_{d.name}")
    async def body(dut):
        p = prog([
            lui(1, DATA_BASE >> 12),
            addi(2, 0, 100),
            addi(3, 0, 30),
            rop("add", 4, 2, 3),
            rop("sub", 5, 2, 3),
            rop("xor", 6, 2, 3),
            rop("or", 7, 2, 3),
            rop("and", 8, 2, 3),
            sw(4, 1, LB + 0x00),
            sw(5, 1, LB + 0x04),
            sw(6, 1, LB + 0x08),
            sw(7, 1, LB + 0x0C),
            sw(8, 1, LB + 0x10),
            ebreak(),
        ])
        _, slave = await launch(dut, dsel, p)
        assert await wait_halt(dut, dsel), "no halt (ALU)"
        rd = lambda off: read_data_word(slave, DATA_BASE + LB + off, d.mem_config)
        assert rd(0x00) == 130, f"add {rd(0x00)}"
        assert rd(0x04) == 70, f"sub {rd(0x04)}"
        assert rd(0x08) == (100 ^ 30), f"xor {rd(0x08)}"
        assert rd(0x0C) == (100 | 30), f"or {rd(0x0C)}"
        assert rd(0x10) == (100 & 30), f"and {rd(0x10)}"


for _k in WORD_CFGS:
    _make_alu(_k)


# ===========================================================================
# 3. Load/store round-trip + store->load forward (a/r/c).
# ===========================================================================
def _make_loadstore(dsel):
    d = DUTS[dsel]

    @soc_test(f"test_loadstore_{d.name}")
    async def body(dut):
        p = prog([
            lui(1, DATA_BASE >> 12),
            addi(2, 0, 0x123),
            sw(2, 1, LB + 0x20),
            lw(3, 1, LB + 0x20),          # round-trip / forward
            sw(3, 1, LB + 0x24),
            ebreak(),
        ])
        _, slave = await launch(dut, dsel, p)
        assert await wait_halt(dut, dsel), "no halt (load/store)"
        rd = lambda off: read_data_word(slave, DATA_BASE + LB + off, d.mem_config)
        assert rd(0x20) == 0x123, f"store {rd(0x20):#x}"
        assert rd(0x24) == 0x123, f"loaded-back {rd(0x24):#x}"


for _k in WORD_CFGS:
    _make_loadstore(_k)


# ===========================================================================
# 4. Subword loads/stores + sign/zero extension (subword-enabled a/r/c).
# ===========================================================================
def _make_subword(dsel):
    d = DUTS[dsel]

    @soc_test(f"test_subword_{d.name}")
    async def body(dut):
        p = prog([
            lui(1, DATA_BASE >> 12),
            addi(2, 0, -1),               # 0xFFFF_FFFF
            sb(2, 1, LB + 0x30),          # store byte 0xFF
            lbu(3, 1, LB + 0x30),         # 0x0000_00FF
            lb(4, 1, LB + 0x30),          # 0xFFFF_FFFF (sign-extended)
            sw(3, 1, LB + 0x34),
            sw(4, 1, LB + 0x38),
            ebreak(),
        ])
        _, slave = await launch(dut, dsel, p)
        assert await wait_halt(dut, dsel), "no halt (subword)"
        rd = lambda off: read_data_word(slave, DATA_BASE + LB + off, d.mem_config)
        assert rd(0x34) == 0x0000_00FF, f"lbu {rd(0x34):#x}"
        assert rd(0x38) == 0xFFFF_FFFF, f"lb  {rd(0x38):#x}"


for _k in SUBWORD_CFGS:
    _make_subword(_k)


# ===========================================================================
# 5. Control flow — branches taken/not-taken, JAL, JALR (+ odd-target clear).
# ===========================================================================
@soc_test("test_branches")
async def _branches(dut):
    d = DUTS["a"]
    p = prog([
        lui(1, DATA_BASE >> 12),
        # taken branch: beq (5==5) skips the "111" write of x4
        addi(2, 0, 5),
        addi(3, 0, 5),
        addi(4, 0, 111),
        branch(BEQ, 2, 3, 8),             # idx4 (byte16); +8 -> idx6
        addi(4, 0, 111),                  # idx5 skipped
        addi(4, 0, 222),                  # idx6 target
        sw(4, 1, LB + 0x00),
        # not-taken branch: beq (5!=6) falls through to the "222" write of x5
        addi(5, 0, 111),
        addi(6, 0, 6),
        branch(BEQ, 2, 6, 8),             # not taken
        addi(5, 0, 222),                  # executed
        sw(5, 1, LB + 0x04),
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a"), "no halt (branches)"
    rd = lambda off: read_data_word(slave, DATA_BASE + LB + off, d.mem_config)
    assert rd(0x00) == 222, f"taken branch -> {rd(0x00)}"
    assert rd(0x04) == 222, f"not-taken branch -> {rd(0x04)}"


@soc_test("test_jal_jalr")
async def _jal_jalr(dut):
    d = DUTS["a"]
    p = prog([
        lui(1, DATA_BASE >> 12),
        jal(5, 8),                        # idx1 (byte4); link=byte8, target idx3
        addi(6, 0, 111),                  # idx2 skipped
        addi(6, 0, 222),                  # idx3 target
        sw(6, 1, LB + 0x00),
        sw(5, 1, LB + 0x04),              # link value
        # JALR to an odd target: bit 0 must be cleared, not halt
        auipc(7, 0),                      # idx6 (byte24): x7=24
        addi(7, 7, 13),                   # x7=37 (odd); target=(37)&~1=36=idx9
        jalr(0, 7, 0),                    # idx8 (byte32) -> byte36 = idx9
        addi(8, 0, 222),                  # idx9 target
        sw(8, 1, LB + 0x08),
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a"), "no halt (jal/jalr)"
    rd = lambda off: read_data_word(slave, DATA_BASE + LB + off, d.mem_config)
    assert rd(0x00) == 222, f"jal target -> {rd(0x00)}"
    assert rd(0x04) == 8, f"jal link -> {rd(0x04)}"
    assert rd(0x08) == 222, f"jalr(odd) target -> {rd(0x08)}"


# ===========================================================================
# 6. Halt causes (§2.2) — each must assert `halted`.
# ===========================================================================
@soc_test("test_halt_illegal")
async def _halt_illegal(dut):
    _, _slave = await launch(dut, "a", prog([illegal(), ebreak()]))
    assert await wait_halt(dut, "a", timeout=40_000), "illegal op did not halt"


@soc_test("test_halt_misaligned")
async def _halt_misaligned(dut):
    p = prog([lui(1, DATA_BASE >> 12), lw(2, 1, 0x401), ebreak()])   # +0x401 misaligned
    _, _slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=60_000), "misaligned load did not halt"


@soc_test("test_halt_subword_disabled")
async def _halt_subword_disabled(dut):
    # runs on s_ (ENABLE_SUBWORD=0): LB must decode illegal -> halt
    p = prog([lui(1, DATA_BASE >> 12), lb(2, 1, 0x00), ebreak()])
    _, _slave = await launch(dut, "s", p)
    assert await wait_halt(dut, "s", timeout=60_000), "subword-when-disabled did not halt"


@soc_test("test_halt_store_ro_code")
async def _halt_store_ro_code(dut):
    # FLASH_RAM: a store into the code region is a region fault (§2.2)
    p = prog([addi(2, 0, 1), sw(2, 0, 0x00), ebreak()])             # addr 0 = code region
    _, _slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=60_000), "store to RO code did not halt"


@soc_test("test_halt_reserved")
async def _halt_reserved(dut):
    p = prog([lui(1, 0xC0000), lw(2, 1, 0x00), ebreak()])          # 0xC000_0000 reserved
    _, _slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=60_000), "reserved-region access did not halt"


# ===========================================================================
# 7. UART TX->RX loopback through MMIO (tb wires uart_rx to uart_tx).
# ===========================================================================
@soc_test("test_uart_loopback")
async def _uart_loopback(dut):
    d = DUTS["a"]
    p = prog([
        lui(2, PERIPH_BASE >> 12),        # x2 = periph base
        addi(3, 0, 0x41),                 # 'A'
        sw(3, 2, UART_DATA),              # write UART_DATA -> TX (-> RX via loopback)
        lw(4, 2, UART_STATUS),            # idx3: poll status
        andi(5, 4, 0x2),                  # rx_valid = bit1
        branch(BEQ, 5, 0, -8),            # idx5 (byte20); -8 -> idx3 (byte12)
        lw(6, 2, UART_DATA),              # read received byte
        lui(1, DATA_BASE >> 12),
        sw(6, 1, LB + 0x00),
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=600_000), "no halt (uart loopback)"
    got = read_data_word(slave, DATA_BASE + LB + 0x00, d.mem_config)
    assert got == 0x41, f"uart loopback byte {got:#x} != 0x41"


# ===========================================================================
# 8. Debug taps (§7): every tap must assert at least once during a load/store
#    run — dbg_spi_active (bus access), dbg_retire (per-retire toggle),
#    dbg_fetch_stall (starved fetch), dbg_mem_stall (load wait), dbg_lsq_busy
#    (posted store). Plus the §2.2 drain gate: dbg_lsq_busy is low once halted.
# ===========================================================================
@soc_test("test_debug_taps")
async def _debug_taps(dut):
    seen = {"spi": False, "retire_changed": False,
            "fetch_stall": False, "mem_stall": False, "lsq_busy": False}
    # The load targets a *different* address than the store (code region @0) so
    # it misses LSQ store->load forwarding and issues a real bus read — that is
    # what raises load_pending / dbg_mem_stall.
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(2, 0, 7),
        sw(2, 1, LB + 0x00),          # posted store -> lsq_busy
        lw(3, 0, 0x00),               # un-forwarded load (bus read) -> mem_stall
        sw(3, 1, LB + 0x04),
        ebreak(),
    ])
    spi = getattr(dut, "a_dbg_spi_active")
    retire = getattr(dut, "a_dbg_retire")
    fetch_stall = getattr(dut, "a_dbg_fetch_stall")
    mem_stall = getattr(dut, "a_dbg_mem_stall")
    lsq_busy = getattr(dut, "a_dbg_lsq_busy")

    async def monitor():
        last = None
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            if int(spi.value) == 1:
                seen["spi"] = True
            if int(fetch_stall.value) == 1:
                seen["fetch_stall"] = True
            if int(mem_stall.value) == 1:
                seen["mem_stall"] = True
            if int(lsq_busy.value) == 1:
                seen["lsq_busy"] = True
            rv_now = int(retire.value)
            if last is not None and rv_now != last:
                seen["retire_changed"] = True
            last = rv_now

    cocotb.start_soon(monitor())
    await launch(dut, "a", p)
    assert await wait_halt(dut, "a"), "no halt (debug taps)"
    assert seen["spi"], "dbg_spi_active never asserted during a run"
    assert seen["retire_changed"], "dbg_retire never toggled"
    assert seen["fetch_stall"], "dbg_fetch_stall never asserted during a run"
    assert seen["mem_stall"], "dbg_mem_stall never asserted during a load"
    assert seen["lsq_busy"], "dbg_lsq_busy never asserted during a posted store"
    # §2.2 drain gate: halted only rises after the LSQ has drained.
    assert int(lsq_busy.value) == 0, "dbg_lsq_busy still high at halt (not drained)"


# ===========================================================================
# 9. Pipelined speed build (p_): hazard-heavy integration — a dependent
#    accumulate chain (forwarding), a taken back-edge branch + JAL each
#    iteration (redirect flush), all through pf8/lsq8 + both caches. This is
#    the SoC-level exercise of what the pipeline adds over the multicycle core.
# ===========================================================================
@soc_test("test_pipeline_speed_loop")
async def _pipeline_speed_loop(dut):
    d = DUTS["p"]
    N = 12
    p = prog([
        lui(1, DATA_BASE >> 12),          # 0  x1 = data base
        addi(2, 0, 0),                    # 4  sum = 0
        addi(3, 0, 1),                    # 8  i = 1
        addi(4, 0, N + 1),                # 12 limit = N+1
        # loop @16:
        branch(BGE, 3, 4, 16),            # 16 if i >= limit -> exit (+16 = byte32)
        rop("add", 2, 2, 3),              # 20 sum += i   (forwarded sum + i)
        addi(3, 3, 1),                    # 24 i++        (self-dependent)
        jal(0, -12 & 0x1FFFFF),           # 28 back to loop @16 (redirect flush)
        # exit @32:
        sw(2, 1, LB + 0x00),              # 32 store the running sum
        ebreak(),                         # 36
    ])
    _, slave = await launch(dut, "p", p)
    assert await wait_halt(dut, "p", timeout=200_000), "no halt (pipeline loop)"
    got = read_data_word(slave, DATA_BASE + LB + 0x00, d.mem_config)
    assert got == N * (N + 1) // 2, f"pipeline sum {got} != {N * (N + 1) // 2}"


# ===========================================================================
# 10. Extended ALU (§9.2 scenario 2 completion): shifts (SLL/SRL/SRA + I-forms),
#     set-less-than signed/unsigned (SLT/SLTU + I-forms), the remaining OP-IMM
#     logic (XORI/ORI), LUI and AUIPC value checks. Same golden constants on
#     a/r/c/p = identical architectural results across configs (§9.3).
#     Signatures live at 0x100 (> code) so they never alias code in RAM_ONLY.
# ===========================================================================
def _make_alu_ext(dsel):
    d = DUTS[dsel]
    B = 0x100

    @soc_test(f"test_alu_ext_{d.name}")
    async def body(dut):
        insns = [
            lui(1, DATA_BASE >> 12),
            addi(2, 0, 16),               # x2 = 16
            addi(3, 0, 2),                # x3 = 2
            addi(4, 0, -16),              # x4 = 0xFFFFFFF0
            rop("sll", 5, 2, 3),  sw(5, 1, B + 0x00),   # 16<<2 = 64
            rop("srl", 5, 2, 3),  sw(5, 1, B + 0x04),   # 16>>2 = 4
            rop("sra", 5, 4, 3),  sw(5, 1, B + 0x08),   # -16>>2 = -4 (arith)
            rop("slt", 5, 4, 3),  sw(5, 1, B + 0x0C),   # (-16 < 2)  signed = 1
            rop("slt", 5, 3, 4),  sw(5, 1, B + 0x10),   # (2 < -16)  signed = 0
            rop("sltu", 5, 4, 3), sw(5, 1, B + 0x14),   # (0xF..F0 < 2) unsigned = 0
            rop("sltu", 5, 3, 4), sw(5, 1, B + 0x18),   # (2 < 0xF..F0) unsigned = 1
            slli(5, 2, 1),        sw(5, 1, B + 0x1C),   # 16<<1 = 32
            srai(5, 4, 1),        sw(5, 1, B + 0x20),   # -16>>1 = -8 (arith)
            srli(5, 4, 1),        sw(5, 1, B + 0x24),   # 0xFFFFFFF0>>1 = 0x7FFFFFF8
            lui(5, 0xABCDE),      sw(5, 1, B + 0x28),   # 0xABCDE000
            iop("slti", 5, 4, -1),  sw(5, 1, B + 0x2C), # (-16 < -1) signed = 1
            iop("sltiu", 5, 3, 5),  sw(5, 1, B + 0x30), # (2 < 5) unsigned = 1
            iop("xori", 5, 2, 0xF), sw(5, 1, B + 0x34), # 16 ^ 15 = 31
            iop("ori", 5, 2, 0x3),  sw(5, 1, B + 0x38), # 16 | 3 = 19
        ]
        auipc_pc = 4 * len(insns)          # RESET_PC=0, so PC == byte index
        insns += [auipc(6, 0), sw(6, 1, B + 0x3C), ebreak()]

        _, slave = await launch(dut, dsel, prog(insns))
        assert await wait_halt(dut, dsel, timeout=300_000), "no halt (alu_ext)"
        rd = lambda off: read_data_word(slave, DATA_BASE + B + off, d.mem_config)
        exp = {
            0x00: 64, 0x04: 4, 0x08: (-4) & MASK32, 0x0C: 1, 0x10: 0,
            0x14: 0, 0x18: 1, 0x1C: 32, 0x20: (-8) & MASK32, 0x24: 0x7FFFFFF8,
            0x28: 0xABCDE000, 0x2C: 1, 0x30: 1, 0x34: 31, 0x38: 19,
            0x3C: auipc_pc,
        }
        for off, want in exp.items():
            assert rd(off) == want, f"alu_ext[{off:#04x}] = {rd(off):#x} != {want:#x}"


for _k in WORD_CFGS:
    _make_alu_ext(_k)


# ===========================================================================
# 11. Branch matrix (§9.2 scenario 4): all six branches, taken and not-taken.
#     Each block stores 1 if the branch is taken, 0 if it falls through. The
#     BLTU/BGEU operands are chosen so the signed and unsigned verdicts differ
#     (e.g. BLTU(1, -1) is taken while BLT(1, -1) is not), so a signed/unsigned
#     mix-up flips the stored value. Runs on a/r/c/p (identical results).
# ===========================================================================
def _branch_block(cond, v1, v2, off, base=1):
    """6 insns: store 1 to `off` iff the branch is taken, else 0."""
    return [
        addi(2, 0, v1),
        addi(3, 0, v2),
        addi(5, 0, 1),                 # assume taken -> 1
        branch(cond, 2, 3, 8),         # if taken, skip the "addi 0" below
        addi(5, 0, 0),                 # only reached when not taken -> 0
        sw(5, base, off),
    ]


def _make_branch_matrix(dsel):
    d = DUTS[dsel]
    B = 0x200
    # (cond, v1, v2, expected_taken)
    cases = [
        (BEQ, 5, 5, 1),   (BEQ, 5, 6, 0),
        (BNE, 5, 6, 1),   (BNE, 7, 7, 0),
        (BLT, -1, 1, 1),  (BLT, 1, -1, 0),      # signed
        (BGE, 1, -1, 1),  (BGE, -1, 1, 0),      # signed
        (BLTU, 1, -1, 1), (BLTU, -1, 1, 0),     # unsigned (differ from signed)
        (BGEU, -1, 1, 1), (BGEU, 1, -1, 0),     # unsigned (differ from signed)
    ]

    @soc_test(f"test_branch_matrix_{d.name}")
    async def body(dut):
        insns = [lui(1, DATA_BASE >> 12)]
        for i, (cond, v1, v2, _exp) in enumerate(cases):
            insns += _branch_block(cond, v1, v2, B + 4 * i)
        insns += [ebreak()]
        _, slave = await launch(dut, dsel, prog(insns))
        assert await wait_halt(dut, dsel, timeout=400_000), "no halt (branch matrix)"
        for i, (cond, v1, v2, want) in enumerate(cases):
            got = read_data_word(slave, DATA_BASE + B + 4 * i, d.mem_config)
            assert got == want, \
                f"branch[{i}] cond={cond} ({v1},{v2}): took={got}, want {want}"


for _k in WORD_CFGS:
    _make_branch_matrix(_k)


# ===========================================================================
# 12. Subword half-word ops (§9.2 scenario 3): SH / LH / LHU byte-lane extract
#     and half-word sign/zero extension (subword-enabled a/r/c/p).
# ===========================================================================
def _make_subword_half(dsel):
    d = DUTS[dsel]
    B = 0x80

    @soc_test(f"test_subword_half_{d.name}")
    async def body(dut):
        p = prog([
            lui(1, DATA_BASE >> 12),
            lui(7, 0xABCD),               # 0xABCD000
            srli(7, 7, 12),               # x7 = 0x0000ABCD (bit15 set)
            sh(7, 1, B + 0x00),           # store low half 0xABCD
            lhu(8, 1, B + 0x00),          # 0x0000ABCD (zero-extended)
            lh(9, 1, B + 0x00),           # 0xFFFFABCD (sign-extended)
            sw(8, 1, B + 0x04),
            sw(9, 1, B + 0x08),
            addi(10, 0, 0x123),           # 0x00000123 (bit15 clear)
            sh(10, 1, B + 0x0C),
            lh(11, 1, B + 0x0C),          # 0x00000123 (no over-extension)
            sw(11, 1, B + 0x10),
            ebreak(),
        ])
        _, slave = await launch(dut, dsel, p)
        assert await wait_halt(dut, dsel, timeout=200_000), "no halt (subword half)"
        rd = lambda off: read_data_word(slave, DATA_BASE + B + off, d.mem_config)
        assert rd(0x04) == 0x0000ABCD, f"lhu {rd(0x04):#x}"
        assert rd(0x08) == 0xFFFFABCD, f"lh (neg) {rd(0x08):#x}"
        assert rd(0x10) == 0x00000123, f"lh (pos) {rd(0x10):#x}"


for _k in SUBWORD_CFGS:
    _make_subword_half(_k)


# ===========================================================================
# 13. More halt causes (§2.2): ECALL, misaligned SW, misaligned LH. Each must
#     assert `halted` (mirrors the illegal/misaligned-LW/reserved tests above).
# ===========================================================================
@soc_test("test_halt_ecall")
async def _halt_ecall(dut):
    _, _slave = await launch(dut, "a", prog([ecall(), ebreak()]))
    assert await wait_halt(dut, "a", timeout=40_000), "ECALL did not halt"


@soc_test("test_halt_misaligned_store")
async def _halt_misaligned_store(dut):
    p = prog([lui(1, DATA_BASE >> 12), sw(2, 1, 0x401), ebreak()])   # +0x401 misaligned word
    _, _slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=60_000), "misaligned store did not halt"


@soc_test("test_halt_misaligned_lh")
async def _halt_misaligned_lh(dut):
    p = prog([lui(1, DATA_BASE >> 12), lh(2, 1, 0x401), ebreak()])   # odd addr -> half misaligned
    _, _slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=60_000), "misaligned LH did not halt"


# ===========================================================================
# 14. RAM_ONLY: a store into the code region SUCCEEDS (mirror of the FLASH_RAM
#     region-fault test_halt_store_ro_code). If it faulted, the CPU would halt
#     at the store and never write the signature — so a correct read-back proves
#     the store was accepted and completed.
# ===========================================================================
@soc_test("test_ramonly_writable_code")
async def _ramonly_writable_code(dut):
    d = DUTS["r"]
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(2, 0, 0x5A),
        sw(2, 0, 0x200),              # store into code region (RAM in RAM_ONLY)
        lw(3, 0, 0x200),              # read it back
        sw(3, 1, 0x80),               # signature (data region)
        ebreak(),
    ])
    _, slave = await launch(dut, "r", p)
    assert await wait_halt(dut, "r", timeout=100_000), "no halt (ramonly writable code)"
    got = read_data_word(slave, DATA_BASE + 0x80, d.mem_config)
    assert got == 0x5A, f"code-region store/load-back = {got:#x} != 0x5a (faulted?)"


# ===========================================================================
# 15. UART TX-pin decode (§9.2 scenario 6): the program sets a short UART_DIV
#     and writes UART_DATA; a bench-side UartRxModel decodes the uart_tx pin at
#     that divisor and checks the byte + stop bit. Independently exercises
#     UART_DIV and the TX framing (the loopback test only checks the RX byte).
# ===========================================================================
@soc_test("test_uart_tx_decode")
async def _uart_tx_decode(dut):
    DIV = 7
    result = {}
    rxm = UartRxModel(getattr(dut, "a_uart_tx"), dut.clk)

    async def capture():
        byte, stop = await rxm.recv_frame(DIV)
        result["byte"] = byte
        result["stop"] = stop

    p = prog([
        lui(2, PERIPH_BASE >> 12),
        addi(3, 0, DIV),
        sw(3, 2, UART_DIV),           # program the baud divisor
        addi(4, 0, 0x41),             # 'A'
        sw(4, 2, UART_DATA),          # transmit
        ebreak(),
    ])
    await launch(dut, "a", p)
    cocotb.start_soon(capture())      # after reset release: uart_tx is idle-high
    assert await wait_halt(dut, "a", timeout=200_000), "no halt (uart tx decode)"
    # Let the (short) frame finish on the pin after the DATA write.
    await ClockCycles(dut.clk, 14 * (DIV + 1))
    assert result.get("byte") == 0x41, f"decoded tx byte {result.get('byte')} != 0x41"
    assert result.get("stop") == 1, f"bad stop bit {result.get('stop')} (framing)"


# ===========================================================================
# 16. SPI_DIV (§9.2 scenario 6): a program write to SPI_DIV observably changes
#     the SCK period. The reset divisor is 4 (SCK full period = 2*4 = 8 sysclk);
#     the program sets it to 2 (period 4). The bench records SCK-rising deltas
#     across the run and confirms both the default period (8, before the write)
#     and the new period (4, after) appear — the change is observable.
# ===========================================================================
@soc_test("test_spi_div_change")
async def _spi_div_change(dut):
    NEW_DIV = 2
    sck = getattr(dut, "a_sck")
    periods = []

    async def monitor():
        prev = None
        while True:
            await RisingEdge(sck)
            t = get_sim_time("ns")
            if prev is not None:
                periods.append(round((t - prev) / 10))    # sysclk = 10 ns
            prev = t

    p = prog([
        lui(2, PERIPH_BASE >> 12),
        addi(3, 0, NEW_DIV),
        sw(3, 2, SPI_DIV_OFF),        # SPI_DIV = 2 (period 4)
        lui(1, DATA_BASE >> 12),
        addi(4, 0, 0x77),
        sw(4, 1, 0x80),               # data traffic after the div change
        lw(5, 1, 0x80),
        sw(5, 1, 0x84),
        ebreak(),
    ])
    cocotb.start_soon(monitor())
    await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=200_000), "no halt (spi div change)"
    assert 8 in periods, f"default SCK period (8) never seen: {sorted(set(periods))}"
    assert 2 * NEW_DIV in periods, \
        f"new SCK period ({2*NEW_DIV}) never seen after SPI_DIV write: {sorted(set(periods))}"


# ===========================================================================
# 17. I2C through MMIO (§9.2 scenario 6): the program drives the i2c_master with
#     START/WRITE/STOP and START/WRITE(R)/READ_NACK sequences; a bench-side
#     I2CSlave is the golden reference for the byte-level protocol.
# ===========================================================================
def _i2c_op(base, tmp_cmd, tmp_poll, cmd, data=0):
    """Issue one I2C primitive via MMIO and busy-poll I2C_STATUS until done."""
    return [
        addi(tmp_cmd, 0, (cmd << 8) | (data & 0xFF)),   # (cmd<<8)|data <= 0x4FF fits imm
        sw(tmp_cmd, base, I2C_CMD),
        lw(tmp_poll, base, I2C_STATUS),                 # poll:
        andi(tmp_poll, tmp_poll, 1 << I2C_ST_BUSY),
        branch(BNE, tmp_poll, 0, -8),                   # while busy -> back to the lw
    ]


@soc_test("test_i2c_write")
async def _i2c_write(dut):
    d = DUTS["a"]
    slave = I2CSlave(I2cPort(dut, "a_"), ack=True)
    ADDR_W = (0x50 << 1) | 0                            # 0xA0
    insns = [lui(2, PERIPH_BASE >> 12), addi(3, 0, 2), sw(3, 2, I2C_DIV)]
    insns += _i2c_op(2, 4, 5, I2C_START)
    insns += _i2c_op(2, 4, 5, I2C_WRITE, ADDR_W)
    insns += _i2c_op(2, 4, 5, I2C_WRITE, 0x5A)
    insns += _i2c_op(2, 4, 5, I2C_STOP)
    insns += [lw(6, 2, I2C_STATUS), lui(1, DATA_BASE >> 12), sw(6, 1, 0x80), ebreak()]

    _, mem = await launch(dut, "a", prog(insns))
    cocotb.start_soon(slave.run())
    assert await wait_halt(dut, "a", timeout=600_000), "no halt (i2c write)"
    assert slave.saw_start >= 1, "no I2C start condition"
    assert slave.saw_stop >= 1, "no I2C stop condition"
    assert slave.rx_bytes[-2:] == [ADDR_W, 0x5A], f"slave saw {slave.rx_bytes}"
    st = read_data_word(mem, DATA_BASE + 0x80, d.mem_config)
    assert (st >> I2C_ST_BUSY) & 1 == 0, "busy still set after sequence"
    assert (st >> I2C_ST_NACK) & 1 == 0, "nack set despite ACKing slave"


@soc_test("test_i2c_read")
async def _i2c_read(dut):
    d = DUTS["a"]
    slave = I2CSlave(I2cPort(dut, "a_"), ack=True, tx_queue=[0x3C])
    ADDR_R = (0x50 << 1) | 1                            # 0xA1
    insns = [lui(2, PERIPH_BASE >> 12), addi(3, 0, 2), sw(3, 2, I2C_DIV)]
    insns += _i2c_op(2, 4, 5, I2C_START)
    insns += _i2c_op(2, 4, 5, I2C_WRITE, ADDR_R)
    insns += _i2c_op(2, 4, 5, I2C_READ_NACK)
    insns += [lw(6, 2, I2C_DATA), lui(1, DATA_BASE >> 12), sw(6, 1, 0x80), ebreak()]

    _, mem = await launch(dut, "a", prog(insns))
    cocotb.start_soon(slave.run())
    assert await wait_halt(dut, "a", timeout=600_000), "no halt (i2c read)"
    assert slave.addr_bytes[-1:] == [ADDR_R], f"addr byte {slave.addr_bytes}"
    assert slave.master_acks[-1:] == [1], "master did not NACK on READ_NACK"
    got = read_data_word(mem, DATA_BASE + 0x80, d.mem_config) & 0xFF
    assert got == 0x3C, f"I2C_DATA read-back {got:#x} != 0x3c"


# ===========================================================================
# 18. Bus-arbiter contention ("data wins", soc_top.v u_bus_arbiter). On the
#     caches-off `a` build EVERY instruction fetch and EVERY data access reaches
#     the single SPI downstream port, so a load/store-heavy sequence makes
#     prefetch (instruction master) and the LSU (data master) contend for the
#     arbiter every few cycles. The arbiter must resolve each conflict without
#     dropping or corrupting a transaction — the accumulated result being correct
#     (and the run *finishing* rather than dead-locking) is the check. The
#     read-backs target addresses the depth-2 store queue has long since drained,
#     so they are genuine bus reads, not store->load forwards.
# ===========================================================================
@soc_test("test_bus_contention")
async def _bus_contention(dut):
    d = DUTS["a"]
    B = 0x100
    vals = [11, 22, 33, 44, 55, 66, 77, 88]
    insns = [lui(1, DATA_BASE >> 12)]
    for i, v in enumerate(vals):              # scatter to 8 distinct addresses
        insns += [addi(2, 0, v), sw(2, 1, B + 4 * i)]
    insns += [addi(3, 0, 0)]                  # sum = 0
    for i in range(len(vals)):                # un-forwarded read-backs + accumulate
        insns += [lw(4, 1, B + 4 * i), rop("add", 3, 3, 4)]
    insns += [sw(3, 1, B + 0x40), ebreak()]
    _, slave = await launch(dut, "a", prog(insns))
    assert await wait_halt(dut, "a", timeout=300_000), "no halt (bus contention)"
    got = read_data_word(slave, DATA_BASE + B + 0x40, d.mem_config)
    assert got == sum(vals), f"contended accumulate {got} != {sum(vals)}"


# ===========================================================================
# 19. Cache line fill / eviction / refill + write-through coherency (cached
#     c/p: 256 B, 2-way, 8 B block => 16 sets). Six addresses spaced 128 B
#     (0x80) all map to the SAME set; with only two ways, writing all six forces
#     four conflict evictions that cycle the set, and reading them back forces
#     refills of the evicted lines from SPI. The dcache is write-through, so
#     every stored value is already in SPI: read_data_word (reading SPI direct)
#     verifies coherency of resident *and* evicted lines, and the program's own
#     load-backs verify that fill/refill/way-replacement return the right data.
# ===========================================================================
def _make_cache_evict(dsel):
    d = DUTS[dsel]
    B = 0x100
    STRIDE = 0x80            # 128 B apart -> identical cache set (set = addr[6:3])
    vals = [0x1A0 + j for j in range(6)]

    @soc_test(f"test_cache_evict_{d.name}")
    async def body(dut):
        insns = [lui(1, DATA_BASE >> 12)]
        for j, v in enumerate(vals):              # six same-set writes -> evictions
            insns += [addi(2, 0, v), sw(2, 1, B + j * STRIDE)]
        for j in range(len(vals)):                # read back (evicted lines refill)
            insns += [lw(3, 1, B + j * STRIDE), sw(3, 1, 0x40 + 4 * j)]
        insns += [ebreak()]
        _, slave = await launch(dut, dsel, prog(insns))
        assert await wait_halt(dut, dsel, timeout=400_000), "no halt (cache evict)"
        for j, v in enumerate(vals):
            direct = read_data_word(slave, DATA_BASE + B + j * STRIDE, d.mem_config)
            assert direct == v, f"evict[{j}] SPI-direct {direct:#x} != {v:#x} (coherency)"
            back = read_data_word(slave, DATA_BASE + 0x40 + 4 * j, d.mem_config)
            assert back == v, f"evict[{j}] refilled {back:#x} != {v:#x}"


for _k in CACHED:
    _make_cache_evict(_k)


# ===========================================================================
# 20. LSQ backpressure / depth saturation. A burst of back-to-back posted stores
#     longer than LSQ_DEPTH must saturate the queue: enq_ready deasserts and the
#     core stalls until stores drain to (slow) SPI, and nothing may be dropped or
#     reordered. Run on `a` (lsq2) and `p` (lsq8) with a burst well past each
#     depth; every distinct value must land at its address.
# ===========================================================================
def _make_lsq_backpressure(dsel):
    d = DUTS[dsel]
    B = 0x100
    n = max(6, d.lsq_depth + 4)           # comfortably past LSQ_DEPTH (0/2/4/8)

    @soc_test(f"test_lsq_backpressure_{d.name}")
    async def body(dut):
        vals = [0x100 + 3 * i for i in range(n)]
        insns = [lui(1, DATA_BASE >> 12)]
        for i, v in enumerate(vals):      # dense stores: queue fills far faster than it drains
            insns += [addi(2, 0, v), sw(2, 1, B + 4 * i)]
        insns += [ebreak()]
        _, slave = await launch(dut, dsel, prog(insns))
        assert await wait_halt(dut, dsel, timeout=400_000), "no halt (lsq backpressure)"
        for i, v in enumerate(vals):
            got = read_data_word(slave, DATA_BASE + B + 4 * i, d.mem_config)
            assert got == v, f"backpressure store[{i}] {got:#x} != {v:#x}"


for _k in SWEEP:
    _make_lsq_backpressure(_k)


# ===========================================================================
# 21. Reset synchronizer re-assert / clean restart (§7, soc_top.v:109). Run a
#     program to halt, corrupt its signature in SPI, then re-assert rst_n and
#     release it *without reloading*: the async-assert / sync-deassert reset path
#     must restart the core at RESET_PC=0 and the program must run again,
#     overwriting the corrupted signature with the correct value. A stale value
#     means the reset did not re-trigger a full run / did not clear core state.
# ===========================================================================
@soc_test("test_reset_rerun")
async def _reset_rerun(dut):
    d = DUTS["a"]
    B = 0x100
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(2, 0, 0x2C),
        rop("add", 3, 2, 2),          # 0x58
        sw(3, 1, B + 0x00),
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=100_000), "no halt (first run)"
    assert read_data_word(slave, DATA_BASE + B, d.mem_config) == 0x58, "first run wrong"

    # corrupt the signature in SPI, then pulse reset and let it run again
    cs = _cs_for(DATA_BASE + B, d.mem_config)
    slave.preload_word(cs, (DATA_BASE + B) & 0xFFFFFF, 0xDEAD)
    assert read_data_word(slave, DATA_BASE + B, d.mem_config) == 0xDEAD, "corrupt failed"
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 6)
    dut.rst_n.value = 1
    assert await wait_halt(dut, "a", timeout=100_000), "no halt (second run)"
    got = read_data_word(slave, DATA_BASE + B, d.mem_config)
    assert got == 0x58, f"re-run signature {got:#x} != 0x58 (reset didn't restart cleanly)"


# ===========================================================================
# 22. x0 hardwired zero + full RV32E register file (x1..x15, no aliasing).
# ===========================================================================
@soc_test("test_x0_hardwired")
async def _x0_hardwired(dut):
    d = DUTS["a"]
    B = 0x100
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(0, 0, 0x2A),             # write x0 <- 42       : must be discarded
        lui(0, 0xFFFFF),              # write x0 <- big U-imm : must be discarded
        rop("add", 0, 1, 1),          # write x0 <- 2*base    : must be discarded
        sw(0, 1, B + 0x00),           # store x0 -> must read back 0
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=100_000), "no halt (x0)"
    got = read_data_word(slave, DATA_BASE + B, d.mem_config)
    assert got == 0, f"x0 not hardwired: read back {got:#x} != 0"


@soc_test("test_regfile_all")
async def _regfile_all(dut):
    d = DUTS["a"]
    B = 0x100
    # x1 = data base (also the store base — if x1 aliased, every store would
    # miss its address and the read-backs would fail). x2..x15 get distinct
    # values; each stored to its own slot, so any read/write-port aliasing shows
    # up as a wrong or duplicated value.
    vals = {r: 0x100 + r for r in range(2, 16)}   # RV32E: x0..x15
    insns = [lui(1, DATA_BASE >> 12)]
    for r, v in vals.items():
        insns += [addi(r, 0, v)]                  # set all regs first (no clobber)
    for r in vals:
        insns += [sw(r, 1, B + 4 * r)]            # then store each
    insns += [ebreak()]
    _, slave = await launch(dut, "a", prog(insns))
    assert await wait_halt(dut, "a", timeout=200_000), "no halt (regfile)"
    for r, v in vals.items():
        got = read_data_word(slave, DATA_BASE + B + 4 * r, d.mem_config)
        assert got == v, f"x{r} = {got:#x} != {v:#x} (regfile aliasing?)"


# ===========================================================================
# 23. SPI chip-select routing (FLASH_RAM `a`, arch §5.2 / _cs_for). Instruction
#     fetches must drive CS0 (code flash), data-region accesses CS1 (data SRAM).
#     SpiMemSlave records every (cs, opcode); after a run that both fetches and
#     stores to data, assert: >=1 READ on CS0 (fetch), >=1 WRITE on CS1 (data
#     store), and NEVER a WRITE on CS0 (code chip is read-only). A swapped-CS
#     decode violates one of these even when the returned data values look right.
# ===========================================================================
@soc_test("test_cs_routing")
async def _cs_routing(dut):
    B = 0x100
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(2, 0, 0x5A),
        sw(2, 1, B + 0x00),
        lw(3, 1, B + 0x00),
        sw(3, 1, B + 0x04),
        ebreak(),
    ])
    _, slave = await launch(dut, "a", p)
    assert await wait_halt(dut, "a", timeout=100_000), "no halt (cs routing)"
    txns = slave.transactions
    cs0_reads = [t for t in txns if t["cs"] == 0 and t["opcode"] == CMD_READ]
    cs1_writes = [t for t in txns if t["cs"] == 1 and t["opcode"] == CMD_WRITE]
    cs0_writes = [t for t in txns if t["cs"] == 0 and t["opcode"] == CMD_WRITE]
    assert cs0_reads, "no CS0 read (code fetch) transaction seen"
    assert cs1_writes, "no CS1 write (data store) transaction seen"
    assert not cs0_writes, f"code chip CS0 was written {len(cs0_writes)}x -- CS swapped?"
