# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/mem/spi_mem_ctrl.v — SPI command layer + burst logic
# (over an internally-instantiated spi_phy).
#
# The reference is a Python SPI mode-0 memory-slave model (SpiMemSlave): a
# bit-level slave FSM per chip select, backed by a byte dict. It decodes the
# controller's command byte (03h read / 02h write) and 24-bit address, drives
# MISO from memory on reads, captures MOSI into memory on writes, and records
# one transaction per CS-low span — so a burst continuation shows up as a single
# transaction whose data keeps flowing past a word boundary, and a burst break
# as two transactions with a CS deselect between them.
#
# The tb (test_modules/spi_mem_ctrl_tb.v) instantiates two DUTs so one build
# covers both configs: dut_flash ("FLASH_RAM", prefix f_) and dut_ram
# ("RAM_ONLY", prefix r_). A test picks the relevant Port + Slave.
#
# Repo cocotb rules: the clock is restarted per-test in setup(); every test ends
# with an unconditional trailing `await`.
#
# See docs/verification/spi_mem_ctrl.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, Edge, First, ClockCycles, Timer

# Size codes (req_size) and byte counts.
SIZE_B, SIZE_H, SIZE_W = 0, 1, 2
NBYTES = {SIZE_B: 1, SIZE_H: 2, SIZE_W: 4}

CMD_READ = 0x03
CMD_WRITE = 0x02


# ---------------------------------------------------------------------------
# Port: bundles one DUT's flat signals so helpers are config-agnostic.
# ---------------------------------------------------------------------------
class Port:
    _FIELDS = [
        "req_valid", "req_ready", "req_addr", "req_we", "req_size", "req_wdata",
        "rsp_valid", "rsp_rdata", "burst_abort", "spi_clk_div", "spi_active",
        "sck", "mosi", "miso", "cs0_n", "cs1_n",
    ]

    def __init__(self, dut, prefix):
        self.clk = dut.clk
        for f in self._FIELDS:
            setattr(self, f, getattr(dut, prefix + f))


# ---------------------------------------------------------------------------
# SpiMemSlave: SPI mode-0 memory slave model, one instance per DUT.
# mem[cs] is a dict {24-bit addr -> byte}. transactions logs each CS-low span.
# ---------------------------------------------------------------------------
class SpiMemSlave:
    def __init__(self):
        self.mem = {0: {}, 1: {}}
        self.transactions = []

    def get(self, cs, addr):
        return self.mem[cs].get(addr & 0xFFFFFF, 0)

    def set(self, cs, addr, val):
        self.mem[cs][addr & 0xFFFFFF] = val & 0xFF

    def preload_word(self, cs, addr, value, nbytes=4):
        for i in range(nbytes):
            self.set(cs, addr + i, (value >> (8 * i)) & 0xFF)


async def run_transaction(port, slave, cs):
    """Model one CS-low span on chip `cs`. Samples MOSI on rising SCK, drives
    MISO on falling SCK (mode-0, MSB first). byte 0 = opcode, 1..3 = address,
    4+ = data (auto-incrementing address, so a held-CS burst just keeps going).
    """
    cs_sig = port.cs0_n if cs == 0 else port.cs1_n

    in_byte = 0
    bits = 0
    byte_num = 0
    rise_count = 0
    opcode = None
    start_addr = 0
    ndata = 0

    while True:
        await First(Edge(port.sck), RisingEdge(cs_sig))
        await Timer(1, units="ns")  # settle past the edge before sampling
        if int(cs_sig.value) == 1:
            break  # CS deasserted -> transaction over

        if int(port.sck.value) == 1:
            # Rising edge: sample MOSI (MSB first).
            in_byte = ((in_byte << 1) | int(port.mosi.value)) & 0xFF
            bits += 1
            rise_count += 1
            if bits == 8:
                if byte_num == 0:
                    opcode = in_byte
                    assert opcode in (CMD_READ, CMD_WRITE), \
                        f"unexpected opcode 0x{opcode:02X}"
                elif byte_num == 1:
                    start_addr = in_byte << 16
                elif byte_num == 2:
                    start_addr |= in_byte << 8
                elif byte_num == 3:
                    start_addr |= in_byte
                else:
                    if opcode == CMD_WRITE:
                        slave.set(cs, start_addr + (byte_num - 4), in_byte)
                    ndata += 1
                byte_num += 1
                in_byte = 0
                bits = 0
        else:
            # Falling edge: present the MISO bit the next rising edge will sample.
            # Data bits are rising edges 33.. (opcode+addr = 32); index from 0.
            next_rise = rise_count + 1
            if opcode == CMD_READ and next_rise >= 33:
                dbit = next_rise - 33
                byte_val = slave.get(cs, start_addr + (dbit // 8))
                port.miso.value = (byte_val >> (7 - (dbit % 8))) & 1

    slave.transactions.append(
        dict(cs=cs, opcode=opcode, addr=start_addr, ndata=ndata)
    )


async def slave_loop(port, slave):
    """Wait for a chip select to fall, then model that transaction. Restarted
    per-test (start_soon tasks are cancelled at test end)."""
    while True:
        await First(FallingEdge(port.cs0_n), FallingEdge(port.cs1_n))
        await Timer(1, units="ns")
        if int(port.cs0_n.value) == 0:
            cs = 0
        elif int(port.cs1_n.value) == 0:
            cs = 1
        else:
            continue
        await run_transaction(port, slave, cs)


# ---------------------------------------------------------------------------
# Bus master helpers (internal bus, single outstanding).
# ---------------------------------------------------------------------------
async def do_request(port, addr, we, size, wdata=0):
    """Drive one internal-bus request and return rsp_rdata. Holds req_valid
    until accepted (req_ready sampled pre-edge), then waits for rsp_valid."""
    port.req_addr.value = addr
    port.req_we.value = 1 if we else 0
    port.req_size.value = size
    port.req_wdata.value = wdata
    port.req_valid.value = 1
    while True:
        await Timer(1, units="ns")
        ready = int(port.req_ready.value)
        await RisingEdge(port.clk)
        if ready:
            break
    port.req_valid.value = 0
    return await wait_rsp(port)


async def wait_rsp(port):
    while True:
        await RisingEdge(port.clk)
        await Timer(1, units="ns")
        if int(port.rsp_valid.value) == 1:
            return int(port.rsp_rdata.value)


async def do_read(port, addr, size):
    return await do_request(port, addr, we=False, size=size)


async def do_write(port, addr, size, wdata):
    await do_request(port, addr, we=True, size=size, wdata=wdata)


async def flush(port):
    """Force a CS deselect so the slave records the final (held-CS) transaction.
    burst_abort is honored in HOLD, where the controller sits after a word."""
    port.burst_abort.value = 1
    for _ in range(300):
        await RisingEdge(port.clk)
        await Timer(1, units="ns")
        if int(port.cs0_n.value) == 1 and int(port.cs1_n.value) == 1:
            break
    port.burst_abort.value = 0
    await ClockCycles(port.clk, 2)


def expected_word(slave, cs, spi_addr, nbytes):
    """The little-endian value the controller should return for a read."""
    val = 0
    for i in range(nbytes):
        val |= slave.get(cs, spi_addr + i) << (8 * i)
    return val


# ---------------------------------------------------------------------------
# Per-test setup.
# ---------------------------------------------------------------------------
async def setup(dut):
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in ("f_", "r_"):
        getattr(dut, p + "req_valid").value = 0
        getattr(dut, p + "req_addr").value = 0
        getattr(dut, p + "req_we").value = 0
        getattr(dut, p + "req_size").value = 0
        getattr(dut, p + "req_wdata").value = 0
        getattr(dut, p + "burst_abort").value = 0
        getattr(dut, p + "spi_clk_div").value = 2
        getattr(dut, p + "miso").value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


def start_slaves(dut):
    """Build Ports + Slaves and launch a slave model for each DUT. Returns
    ((flash_port, flash_slave), (ram_port, ram_slave))."""
    fp, fs = Port(dut, "f_"), SpiMemSlave()
    rp, rs = Port(dut, "r_"), SpiMemSlave()
    cocotb.start_soon(slave_loop(fp, fs))
    cocotb.start_soon(slave_loop(rp, rs))
    return (fp, fs), (rp, rs)


# ===========================================================================
# 1: reads — opcode/address/endianness across word, half, byte.
# ===========================================================================
@cocotb.test()
async def test_read_sizes(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    # code region (addr[31:30]=00 -> CS0/flash), SPI addr = addr[23:0]
    fs.preload_word(0, 0x001234, 0xDEADBEEF)
    for size in (SIZE_W, SIZE_H, SIZE_B):
        n = NBYTES[size]
        got = await do_read(fp, 0x00001234, size)
        exp = expected_word(fs, 0, 0x001234, n)
        assert got == exp, f"read size {size}: got 0x{got:08X} exp 0x{exp:08X}"
    await flush(fp)

    # framing: opcode 03h, address, correct byte counts per transaction
    assert [t["opcode"] for t in fs.transactions] == [CMD_READ] * 3
    assert all(t["cs"] == 0 and t["addr"] == 0x001234 for t in fs.transactions)
    assert [t["ndata"] for t in fs.transactions] == [4, 2, 1]
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 2: writes — opcode/address/endianness into memory across sizes.
# ===========================================================================
@cocotb.test()
async def test_write_sizes(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    # data region (addr[31:30]=01 -> CS1/SRAM)
    await do_write(fp, 0x40000100, SIZE_W, 0x11223344)
    await do_write(fp, 0x40000200, SIZE_H, 0xAABB)
    await do_write(fp, 0x40000300, SIZE_B, 0xC5)
    await flush(fp)

    # little-endian: byte at spi addr A is the LSB
    assert fs.get(1, 0x000100) == 0x44 and fs.get(1, 0x000103) == 0x11
    assert fs.get(1, 0x000200) == 0xBB and fs.get(1, 0x000201) == 0xAA
    assert fs.get(1, 0x000300) == 0xC5
    assert [t["opcode"] for t in fs.transactions] == [CMD_WRITE] * 3
    assert all(t["cs"] == 1 for t in fs.transactions)
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 3: read burst continuation — consecutive same-CS words share one command.
# ===========================================================================
@cocotb.test()
async def test_read_burst(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    base = 0x00002000
    for i in range(4):
        fs.preload_word(0, 0x002000 + 4 * i, 0x1000 + i)
    for i in range(4):
        got = await do_read(fp, base + 4 * i, SIZE_W)
        assert got == 0x1000 + i, f"burst word {i}: got 0x{got:X}"
    await flush(fp)

    # One transaction (CS never rose), 16 data bytes, single command+address.
    assert len(fs.transactions) == 1, f"expected 1 burst txn, got {len(fs.transactions)}"
    assert fs.transactions[0]["ndata"] == 16
    assert fs.transactions[0]["addr"] == 0x002000
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 4: write burst continuation on the SRAM.
# ===========================================================================
@cocotb.test()
async def test_write_burst(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    base = 0x40004000
    for i in range(3):
        await do_write(fp, base + 4 * i, SIZE_W, 0xC0DE0000 + i)
    await flush(fp)

    assert len(fs.transactions) == 1, f"expected 1 write-burst txn, got {len(fs.transactions)}"
    assert fs.transactions[0]["ndata"] == 12
    for i in range(3):
        got = expected_word(fs, 1, 0x004000 + 4 * i, 4)
        assert got == 0xC0DE0000 + i, f"burst write word {i}: mem 0x{got:08X}"
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 5: direction change breaks the burst (read then write, consecutive addr).
# ===========================================================================
@cocotb.test()
async def test_direction_change_break(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    fs.preload_word(1, 0x005000, 0x55555555)
    await do_read(fp, 0x40005000, SIZE_W)
    await do_write(fp, 0x40005004, SIZE_W, 0x99999999)
    await flush(fp)

    assert len(fs.transactions) == 2, "direction change must break the burst"
    assert fs.transactions[0]["opcode"] == CMD_READ
    assert fs.transactions[1]["opcode"] == CMD_WRITE
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 6: FLASH_RAM region-boundary break — consecutive bus addr, chip switches.
# ===========================================================================
@cocotb.test()
async def test_flash_region_boundary_break(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    # 0x3FFF_FFFC (code -> CS0, spi 0xFFFFFC) then 0x4000_0000 (data -> CS1, spi 0)
    fs.preload_word(0, 0xFFFFFC, 0xAAAA0000)
    fs.preload_word(1, 0x000000, 0xBBBB1111)
    w0 = await do_read(fp, 0x3FFFFFFC, SIZE_W)
    w1 = await do_read(fp, 0x40000000, SIZE_W)
    await flush(fp)

    assert w0 == 0xAAAA0000 and w1 == 0xBBBB1111
    assert len(fs.transactions) == 2, "region boundary must break the burst"
    assert fs.transactions[0]["cs"] == 0 and fs.transactions[0]["addr"] == 0xFFFFFC
    assert fs.transactions[1]["cs"] == 1 and fs.transactions[1]["addr"] == 0x000000
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 7: RAM_ONLY SPI-address wrap break — low-24 match but the carry breaks it.
# ===========================================================================
@cocotb.test()
async def test_ram_wrap_break(dut):
    await setup(dut)
    _, (rp, rs) = start_slaves(dut)

    # bus 0x00FF_FFFC -> spi 0xFFFFFC, then bus 0x0100_0000 -> spi 0x000000.
    rs.preload_word(0, 0xFFFFFC, 0x1234ABCD)
    rs.preload_word(0, 0x000000, 0x5678EF01)
    w0 = await do_read(rp, 0x00FFFFFC, SIZE_W)
    w1 = await do_read(rp, 0x01000000, SIZE_W)
    await flush(rp)

    assert w0 == 0x1234ABCD and w1 == 0x5678EF01
    assert len(rs.transactions) == 2, "SPI-address wrap must break the burst"
    assert rs.transactions[0]["addr"] == 0xFFFFFC
    assert rs.transactions[1]["addr"] == 0x000000
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 8: non-consecutive address breaks the burst.
# ===========================================================================
@cocotb.test()
async def test_gap_break(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    fs.preload_word(0, 0x006000, 0x0A0A0A0A)
    fs.preload_word(0, 0x006010, 0x0B0B0B0B)
    await do_read(fp, 0x00006000, SIZE_W)
    await do_read(fp, 0x00006010, SIZE_W)  # +16, not consecutive
    await flush(fp)

    assert len(fs.transactions) == 2, "address gap must break the burst"
    assert fs.transactions[0]["addr"] == 0x006000
    assert fs.transactions[1]["addr"] == 0x006010
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 9: burst_abort at word granularity — in-flight word completes before CS rises.
# ===========================================================================
@cocotb.test()
async def test_burst_abort_word_granularity(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    for i in range(2):
        fs.preload_word(0, 0x007000 + 4 * i, 0x7000 + i)

    # Issue word0; assert burst_abort mid-transfer, then check its response still
    # arrives while CS is still low, and only afterwards does CS deselect.
    fp.req_addr.value = 0x00007000
    fp.req_we.value = 0
    fp.req_size.value = SIZE_W
    fp.req_valid.value = 1
    while True:
        await Timer(1, units="ns")
        ready = int(fp.req_ready.value)
        await RisingEdge(fp.clk)
        if ready:
            break
    fp.req_valid.value = 0

    # Assert burst_abort while the data word is still shifting (CS low).
    await ClockCycles(fp.clk, 5)
    assert int(fp.spi_active.value) == 1, "word should still be transferring"
    fp.burst_abort.value = 1

    rdata = await wait_rsp(fp)
    await Timer(1, units="ns")
    assert rdata == 0x7000, f"aborted word must still return data, got 0x{rdata:X}"
    assert int(fp.spi_active.value) == 1, "CS must still be low when rsp fires (word granularity)"

    # CS now deselects; the next consecutive read is a fresh command.
    for _ in range(300):
        await RisingEdge(fp.clk)
        await Timer(1, units="ns")
        if int(fp.spi_active.value) == 0:
            break
    assert int(fp.spi_active.value) == 0, "CS must deselect after the aborted word"
    fp.burst_abort.value = 0

    w1 = await do_read(fp, 0x00007004, SIZE_W)
    await flush(fp)
    assert w1 == 0x7001
    assert len(fs.transactions) == 2, "abort must force a fresh command for word1"
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 10: 16 MB aliasing — addr[29:24] ignored, no halt.
# ===========================================================================
@cocotb.test()
async def test_address_aliasing(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    fs.preload_word(0, 0x00ABCD, 0xFEEDFACE)
    # addr[29:24] = 0x3F (non-zero) must map to the same SPI address 0x00ABCD.
    got = await do_read(fp, 0x3F00ABCD, SIZE_W)
    await flush(fp)
    assert got == 0xFEEDFACE, f"aliased read got 0x{got:08X}"
    assert fs.transactions[0]["addr"] == 0x00ABCD
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 11: CS deselect timing — CS high >= one SCK period between broken frames.
# ===========================================================================
@cocotb.test()
async def test_deselect_timing(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    div = 4
    fp.spi_clk_div.value = div
    fs.preload_word(0, 0x008000, 0x1)
    fs.preload_word(0, 0x008010, 0x2)

    await do_read(fp, 0x00008000, SIZE_W)   # word0 -> HOLD (CS low)
    # Issue a non-consecutive read; the controller deselects, then re-commands.
    # Measure the CS-high span.
    fp.req_addr.value = 0x00008010
    fp.req_we.value = 0
    fp.req_size.value = SIZE_W
    fp.req_valid.value = 1

    high = 0
    saw_high = False
    for _ in range(400):
        await RisingEdge(fp.clk)
        await Timer(1, units="ns")
        cs_high = int(fp.cs0_n.value) == 1 and int(fp.cs1_n.value) == 1
        if cs_high:
            saw_high = True
            high += 1
        elif saw_high and int(fp.spi_active.value) == 1:
            break  # CS asserted again for the fresh command
    fp.req_valid.value = 0
    await wait_rsp(fp)
    await flush(fp)

    assert high >= 2 * div, f"deselect {high} cycles < one SCK period ({2*div})"
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 12: CS mapping — FLASH_RAM code/data -> CS0/CS1; RAM_ONLY both -> CS0.
# ===========================================================================
@cocotb.test()
async def test_cs_mapping(dut):
    await setup(dut)
    (fp, fs), (rp, rs) = start_slaves(dut)

    # FLASH_RAM: code region -> CS0, data region -> CS1.
    fs.preload_word(0, 0x000000, 0xC0DE0001)
    fs.preload_word(1, 0x000000, 0xDA7A0002)
    assert await do_read(fp, 0x00000000, SIZE_W) == 0xC0DE0001
    await flush(fp)
    assert fs.transactions[-1]["cs"] == 0
    assert await do_read(fp, 0x40000000, SIZE_W) == 0xDA7A0002
    await flush(fp)
    assert fs.transactions[-1]["cs"] == 1

    # RAM_ONLY: both code and data regions -> CS0; CS1_n stays high.
    rs.preload_word(0, 0x000000, 0x5A5A0003)
    assert await do_read(rp, 0x00000000, SIZE_W) == 0x5A5A0003
    assert int(rp.cs1_n.value) == 1, "RAM_ONLY CS1_n must stay inactive"
    await flush(rp)
    assert await do_read(rp, 0x40000000, SIZE_W) == 0x5A5A0003  # data region aliases CS0
    await flush(rp)
    assert all(t["cs"] == 0 for t in rs.transactions)
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 13: SPI_DIV takes effect only at the next CS assertion (§6.4).
# ===========================================================================
@cocotb.test()
async def test_div_latched_per_frame(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)

    fp.spi_clk_div.value = 4
    fs.preload_word(0, 0x009000, 0xABCDEF01)

    # Start a frame at div=4, then change spi_clk_div mid-frame; measure the SCK
    # half-period actually used this frame (must stay 4, not the new value).
    fp.req_addr.value = 0x00009000
    fp.req_we.value = 0
    fp.req_size.value = SIZE_W
    fp.req_valid.value = 1
    while True:
        await Timer(1, units="ns")
        ready = int(fp.req_ready.value)
        await RisingEdge(fp.clk)
        if ready:
            break
    fp.req_valid.value = 0
    fp.spi_clk_div.value = 1          # change mid-frame; must not take effect now

    # Measure one SCK half-period (sysclk cycles while SCK stays high).
    await RisingEdge(fp.sck)
    half = 0
    while int(fp.sck.value) == 1:
        await RisingEdge(fp.clk)
        await Timer(1, units="ns")
        half += 1
    assert half == 4, f"mid-frame SPI_DIV change leaked: half-period {half}, expected 4"

    got = await wait_rsp(fp)
    assert got == 0xABCDEF01
    await flush(fp)
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 14: reset / idle levels.
# ===========================================================================
@cocotb.test()
async def test_reset_idle(dut):
    await setup(dut)
    start_slaves(dut)
    await Timer(1, units="ns")
    for p in ("f_", "r_"):
        assert int(getattr(dut, p + "cs0_n").value) == 1, "CS0_n must idle high"
        assert int(getattr(dut, p + "cs1_n").value) == 1, "CS1_n must idle high"
        assert int(getattr(dut, p + "sck").value) == 0, "SCK must idle low"
        assert int(getattr(dut, p + "mosi").value) == 0, "MOSI must idle low"
        assert int(getattr(dut, p + "req_ready").value) == 1, "req_ready high when idle"
        assert int(getattr(dut, p + "rsp_valid").value) == 0, "no spurious rsp_valid"
        assert int(getattr(dut, p + "spi_active").value) == 0, "spi_active low when idle"
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 15: handshake shape — req_ready low mid-transfer, rsp_valid single pulse.
# ===========================================================================
@cocotb.test()
async def test_handshake_shape(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)
    fs.preload_word(0, 0x00A000, 0x24681357)

    fp.req_addr.value = 0x0000A000
    fp.req_we.value = 0
    fp.req_size.value = SIZE_W
    fp.req_valid.value = 1
    while True:
        await Timer(1, units="ns")
        ready = int(fp.req_ready.value)
        await RisingEdge(fp.clk)
        if ready:
            break
    fp.req_valid.value = 0

    # During the transfer, req_ready must be low (single outstanding).
    await ClockCycles(fp.clk, 6)
    await Timer(1, units="ns")
    assert int(fp.req_ready.value) == 0, "req_ready must be low during a transfer"

    # rsp_valid is exactly one cycle.
    await wait_rsp(fp)
    await RisingEdge(fp.clk)
    await Timer(1, units="ns")
    assert int(fp.rsp_valid.value) == 0, "rsp_valid must be a single-cycle pulse"
    await flush(fp)
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# 16: randomized fuzz vs. the model memory + read scoreboard.
# ===========================================================================
@cocotb.test()
async def test_fuzz(dut):
    await setup(dut)
    (fp, fs), _ = start_slaves(dut)
    rnd = random.Random(0x51CE)

    # Small address window (over both regions) to provoke bursts and breaks.
    def rand_addr():
        region = rnd.choice([0x00000000, 0x40000000])
        return region | (rnd.randint(0, 7) * 4)

    def cs_of(addr):
        return 0 if (addr & 0xC0000000) == 0 else 1

    for _ in range(40):
        fp.spi_clk_div.value = rnd.choice([1, 2, 4])
        addr = rand_addr()
        cs = cs_of(addr)
        spi_addr = addr & 0xFFFFFF
        if rnd.random() < 0.5:
            wd = rnd.randint(0, 0xFFFFFFFF)
            await do_write(fp, addr, SIZE_W, wd)
        else:
            got = await do_read(fp, addr, SIZE_W)
            exp = expected_word(fs, cs, spi_addr, 4)
            assert got == exp, f"fuzz read @0x{addr:08X}: got 0x{got:08X} exp 0x{exp:08X}"
        if rnd.random() < 0.2:
            await flush(fp)  # occasional forced deselect
    await flush(fp)
    await ClockCycles(dut.clk, 1)
