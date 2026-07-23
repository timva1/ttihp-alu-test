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

import rv32soc as rv
from rv32soc import (
    DUTS, DATA_BASE, PERIPH_BASE,
    UART_DATA, UART_STATUS, SYS_ID_OFF,
    prog, lui, addi, andi, rop, sw, lw, sb, lb, lbu, sh, lh,
    branch, jal, jalr, auipc, ecall, ebreak, illegal,
    BEQ, BNE, expected_sys_id, read_data_word, wait_halt, idle_and_reset, launch,
)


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


for _k in ("a", "r", "c", "s"):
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


for _k in ("a", "r", "c"):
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


for _k in ("a", "r", "c"):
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


for _k in ("a", "r", "c"):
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
# 8. Debug taps (§7): dbg_spi_active pulses and dbg_retire toggles during a run.
# ===========================================================================
@soc_test("test_debug_taps")
async def _debug_taps(dut):
    seen = {"spi": False, "retire_changed": False}
    p = prog([
        lui(1, DATA_BASE >> 12),
        addi(2, 0, 7),
        sw(2, 1, LB + 0x00),
        ebreak(),
    ])
    spi = getattr(dut, "a_dbg_spi_active")
    retire = getattr(dut, "a_dbg_retire")

    async def monitor():
        last = None
        while True:
            await RisingEdge(dut.clk)
            await Timer(1, unit="ns")
            if int(spi.value) == 1:
                seen["spi"] = True
            rv_now = int(retire.value)
            if last is not None and rv_now != last:
                seen["retire_changed"] = True
            last = rv_now

    cocotb.start_soon(monitor())
    await launch(dut, "a", p)
    assert await wait_halt(dut, "a"), "no halt (debug taps)"
    assert seen["spi"], "dbg_spi_active never asserted during a run"
    assert seen["retire_changed"], "dbg_retire never toggled"
