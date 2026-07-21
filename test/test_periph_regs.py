# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/periph/periph_regs.v — the single slave on the
# peripheral bus. It does the coarse "which peripheral" decode on
# req_addr[7:4], forwards the single-cycle register-access strobe to uart.v /
# i2c_master.v (mocked here through the uart_rdata / i2c_rdata input ports),
# owns SPI_DIV and SYS_ID, muxes read data, and forms the bus response
# (req_ready / rsp_valid / rsp_rdata).
#
# The golden reference is a small Python model (ref_decode) of the coarse
# decode + read mux; SYS_ID expected values come from expected_sys_id(), the
# documented lossless bit map. See docs/verification/periph_regs.md.
#
# Repo cocotb rules: the clock is restarted per-test in setup(); every test
# ends with an unconditional trailing await.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, ClockCycles, Timer

# ---- region codes (req_addr[7:4]) and offsets ----
REGION_UART = 0x0        # 0x00..0x0F
REGION_I2C  = 0x1        # 0x10..0x1F
REGION_SPI  = 0x2        # 0x20..0x2F
ADDR_SPI_DIV = 0x20
ADDR_SYS_ID  = 0x24

SIZE_WORD = 0b10

# ---- default DUT parameters (must match periph_regs_tb.v `dut`) ----
DEFAULT_PARAMS = dict(
    SPI_CLK_DIV_RST=4,
    SYS_VERSION=1,
    CORE_ARCH_PIPE=0,
    ENABLE_SUBWORD=1,
    MEM_CONFIG_FLASHRAM=1,
    LSQ_FORWARD=1,
    DCACHE_WRITEALLOC=0,
    CACHE_2WAY=0,
    CACHE_BLOCK8=0,
    PREFETCH_DEPTH_ENC=1,
    LSQ_DEPTH_ENC=1,
    ICACHE_SIZE_ENC=0,
    DCACHE_SIZE_ENC=0,
)

# ---- param sets for the two SYS_ID coverage instances (match the tb) ----
AREA_PARAMS = dict(
    SPI_CLK_DIV_RST=4, SYS_VERSION=0x2A,
    CORE_ARCH_PIPE=0, ENABLE_SUBWORD=0, MEM_CONFIG_FLASHRAM=0, LSQ_FORWARD=0,
    DCACHE_WRITEALLOC=1, CACHE_2WAY=0, CACHE_BLOCK8=0,
    PREFETCH_DEPTH_ENC=1, LSQ_DEPTH_ENC=1, ICACHE_SIZE_ENC=0, DCACHE_SIZE_ENC=0,
)
SPEED_PARAMS = dict(
    SPI_CLK_DIV_RST=4, SYS_VERSION=1,
    CORE_ARCH_PIPE=1, ENABLE_SUBWORD=1, MEM_CONFIG_FLASHRAM=1, LSQ_FORWARD=1,
    DCACHE_WRITEALLOC=0, CACHE_2WAY=1, CACHE_BLOCK8=1,
    PREFETCH_DEPTH_ENC=3, LSQ_DEPTH_ENC=3, ICACHE_SIZE_ENC=4, DCACHE_SIZE_ENC=4,
)

# ---- distinctive mock read buses so the read mux is unambiguous ----
MOCK_UART_RDATA = 0xA5A5_1234
MOCK_I2C_RDATA  = 0x5A5A_ABCD


# ============================================================================
# Reference model
# ============================================================================

def expected_sys_id(p):
    """Build the 32-bit SYS_ID from a param dict per the documented bit map."""
    fp = (
        (p['CORE_ARCH_PIPE']      & 0x1) << 0  |
        (p['ENABLE_SUBWORD']      & 0x1) << 1  |
        (p['MEM_CONFIG_FLASHRAM'] & 0x1) << 2  |
        (p['LSQ_FORWARD']         & 0x1) << 3  |
        (p['DCACHE_WRITEALLOC']   & 0x1) << 4  |
        (p['CACHE_2WAY']          & 0x1) << 5  |
        (p['CACHE_BLOCK8']        & 0x1) << 6  |
        (p['PREFETCH_DEPTH_ENC']  & 0x3) << 7  |
        (p['LSQ_DEPTH_ENC']       & 0x3) << 9  |
        (p['ICACHE_SIZE_ENC']     & 0x7) << 11 |
        (p['DCACHE_SIZE_ENC']     & 0x7) << 14
        # bits [23:17] reserved -> 0
    )
    return ((p['SYS_VERSION'] & 0xFF) << 24) | (fp & 0x00FF_FFFF)


def ref_decode(addr, uart_rd, i2c_rd, spi_div, sys_id):
    """Predict (uart_access, i2c_access, rdata) for one accepted access.
    Strobes assume the request is accepted (req_ready is always 1)."""
    region = (addr >> 4) & 0xF
    off = addr & 0xF
    sel_uart   = region == REGION_UART
    sel_i2c    = region == REGION_I2C
    sel_spidiv = region == REGION_SPI and off == (ADDR_SPI_DIV & 0xF)
    sel_sysid  = region == REGION_SPI and off == (ADDR_SYS_ID & 0xF)
    if sel_uart:     rdata = uart_rd
    elif sel_i2c:    rdata = i2c_rd
    elif sel_spidiv: rdata = spi_div & 0xFF
    elif sel_sysid:  rdata = sys_id
    else:            rdata = 0
    return int(sel_uart), int(sel_i2c), rdata


DEFAULT_SYS_ID = expected_sys_id(DEFAULT_PARAMS)


# ============================================================================
# Bench helpers
# ============================================================================

async def setup(dut):
    """Per-test: (re)start the clock and apply reset. The clock MUST be
    restarted every test — start_soon tasks are cancelled at test end."""
    cocotb.start_soon(Clock(dut.clk, 10, unit='ns').start())
    dut.req_valid.value = 0
    dut.req_we.value = 0
    dut.req_addr.value = 0
    dut.req_size.value = SIZE_WORD
    dut.req_wdata.value = 0
    dut.uart_rdata.value = MOCK_UART_RDATA
    dut.i2c_rdata.value = MOCK_I2C_RDATA
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 2)


async def bus_access(dut, addr, we, wdata=0):
    """Drive one accepted request for a single cycle and return a dict with the
    combinational strobe/periph_* observed during the access cycle and the
    registered rsp_valid/rsp_rdata seen the following cycle."""
    dut.req_valid.value = 1
    dut.req_we.value = we
    dut.req_addr.value = addr & 0xFF
    dut.req_wdata.value = wdata & 0xFFFFFFFF
    dut.req_size.value = SIZE_WORD
    await Timer(1, unit='ns')          # settle combinational decode
    obs = dict(
        req_ready=int(dut.req_ready.value),
        uart_access=int(dut.uart_access.value),
        i2c_access=int(dut.i2c_access.value),
        periph_addr=int(dut.periph_addr.value),
        periph_we=int(dut.periph_we.value),
        periph_wdata=int(dut.periph_wdata.value),
    )
    await RisingEdge(dut.clk)          # RTL registers the response here
    dut.req_valid.value = 0
    dut.req_we.value = 0
    await Timer(1, unit='ns')
    obs['rsp_valid'] = int(dut.rsp_valid.value)
    obs['rsp_rdata'] = int(dut.rsp_rdata.value)
    return obs


async def read_reg(dut, addr):
    """Accepted read; returns rsp_rdata."""
    obs = await bus_access(dut, addr, we=0)
    assert obs['rsp_valid'] == 1, f"no rsp_valid for read of {addr:#04x}"
    return obs['rsp_rdata']


async def write_reg(dut, addr, data):
    """Accepted write; returns the observation dict."""
    return await bus_access(dut, addr, we=1, wdata=data)


# ============================================================================
# Scenarios
# ============================================================================

@cocotb.test()
async def test_reset(dut):
    """1. After reset: no response, req_ready high, SPI_DIV = reset value."""
    await setup(dut)
    assert int(dut.rsp_valid.value) == 0, "rsp_valid set after reset"
    assert int(dut.req_ready.value) == 1, "req_ready not constant 1"
    assert int(dut.spi_div.value) == DEFAULT_PARAMS['SPI_CLK_DIV_RST'], \
        "spi_div not at reset value"
    val = await read_reg(dut, ADDR_SPI_DIV)
    assert val == DEFAULT_PARAMS['SPI_CLK_DIV_RST'], \
        f"SPI_DIV read-back {val:#x} != reset value"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_coarse_decode_strobes(dut):
    """2. Enumerate all 16 region codes: exactly one strobe for UART/I2C,
    none for SPI/SYS/undefined, and only on an accepted request."""
    await setup(dut)
    for region in range(16):
        addr = (region << 4) | 0x0
        obs = await bus_access(dut, addr, we=0)
        exp_uart, exp_i2c, _ = ref_decode(
            addr, MOCK_UART_RDATA, MOCK_I2C_RDATA,
            DEFAULT_PARAMS['SPI_CLK_DIV_RST'], DEFAULT_SYS_ID)
        assert obs['uart_access'] == exp_uart, \
            f"region {region:#x}: uart_access {obs['uart_access']} != {exp_uart}"
        assert obs['i2c_access'] == exp_i2c, \
            f"region {region:#x}: i2c_access {obs['i2c_access']} != {exp_i2c}"
        assert not (obs['uart_access'] and obs['i2c_access']), \
            f"region {region:#x}: both strobes asserted"
    # with no request, no strobe fires
    assert int(dut.uart_access.value) == 0 and int(dut.i2c_access.value) == 0, \
        "strobe asserted with req_valid low"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_strobe_payload_broadcast(dut):
    """3. periph_addr/we/wdata mirror the request regardless of region."""
    await setup(dut)
    for addr, we, wdata in [(0x04, 0, 0), (0x18, 1, 0xDEAD_BEEF),
                            (0x20, 1, 0x33), (0x24, 0, 0), (0x30, 1, 0x1)]:
        obs = await bus_access(dut, addr, we, wdata)
        assert obs['periph_addr'] == (addr & 0xF), \
            f"periph_addr {obs['periph_addr']:#x} != {(addr & 0xF):#x}"
        assert obs['periph_we'] == we, "periph_we mismatch"
        assert obs['periph_wdata'] == (wdata & 0xFFFFFFFF), "periph_wdata mismatch"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_read_mux_and_rsp_timing(dut):
    """4. Each region reads its source and rsp_valid pulses exactly one cycle
    after acceptance."""
    await setup(dut)
    cases = [
        (0x00, MOCK_UART_RDATA),                       # UART
        (0x0C, MOCK_UART_RDATA),                       # UART (any offset in window)
        (0x14, MOCK_I2C_RDATA),                        # I2C
        (ADDR_SPI_DIV, DEFAULT_PARAMS['SPI_CLK_DIV_RST']),
        (ADDR_SYS_ID, DEFAULT_SYS_ID),
        (0x28, 0),                                     # undefined -> 0
        (0xF0, 0),                                     # undefined region -> 0
    ]
    for addr, exp in cases:
        obs = await bus_access(dut, addr, we=0)
        assert obs['rsp_valid'] == 1, f"read {addr:#04x}: rsp_valid not pulsed"
        assert obs['rsp_rdata'] == exp, \
            f"read {addr:#04x}: rsp_rdata {obs['rsp_rdata']:#x} != {exp:#x}"
    # with the bus idle, the registered rsp_valid returns low on the next edge
    await RisingEdge(dut.clk)
    await Timer(1, unit='ns')
    assert int(dut.rsp_valid.value) == 0, "rsp_valid did not return low"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_write_completion(dut):
    """5. A write to every region yields a single rsp_valid 'write complete'
    pulse; an undefined-offset write is a silent no-op that still responds."""
    await setup(dut)
    for addr in [0x00, 0x10, ADDR_SPI_DIV, ADDR_SYS_ID, 0x28]:
        obs = await write_reg(dut, addr, 0x55)
        assert obs['rsp_valid'] == 1, f"write {addr:#04x}: no rsp_valid"
        await RisingEdge(dut.clk)      # bus idle -> registered pulse clears next edge
        await Timer(1, unit='ns')
        assert int(dut.rsp_valid.value) == 0, \
            f"write {addr:#04x}: rsp_valid stayed high >1 cycle"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_spi_div_write_readback_clamp(dut):
    """6. SPI_DIV write / read-back / 0-clamp; SYS_ID write ignored."""
    await setup(dut)

    # nonzero write: stored, read back, and spi_div output all track
    await write_reg(dut, ADDR_SPI_DIV, 0x2A)
    assert int(dut.spi_div.value) == 0x2A, "spi_div output did not update"
    assert await read_reg(dut, ADDR_SPI_DIV) == 0x2A, "SPI_DIV read-back wrong"

    # write 0 -> clamp to 1 everywhere (stored, read-back, output)
    await write_reg(dut, ADDR_SPI_DIV, 0x00)
    assert int(dut.spi_div.value) == 1, "0 not clamped to 1 on spi_div output"
    assert await read_reg(dut, ADDR_SPI_DIV) == 1, "0 not clamped in read-back"

    # only the low byte matters
    await write_reg(dut, ADDR_SPI_DIV, 0xFFFF_FF07)
    assert int(dut.spi_div.value) == 0x07, "SPI_DIV took more than low byte"

    # SYS_ID is read-only: a write must not change it
    await write_reg(dut, ADDR_SYS_ID, 0xFFFF_FFFF)
    assert await read_reg(dut, ADDR_SYS_ID) == DEFAULT_SYS_ID, \
        "SYS_ID changed on write"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_sys_id_encoding(dut):
    """7. SYS_ID matches the documented bit map on both coverage instances,
    which together toggle every fingerprint field; reserved bits [23:17]==0."""
    await setup(dut)
    # drive a read of 0x24 on the shared bus; each instance yields its own const
    dut.req_valid.value = 1
    dut.req_we.value = 0
    dut.req_addr.value = ADDR_SYS_ID
    await RisingEdge(dut.clk)
    dut.req_valid.value = 0
    await Timer(1, unit='ns')
    got_area = int(dut.rsp_rdata_area.value)
    got_speed = int(dut.rsp_rdata_speed.value)
    got_default = int(dut.rsp_rdata.value)

    assert got_default == expected_sys_id(DEFAULT_PARAMS), \
        f"default SYS_ID {got_default:#010x} != {expected_sys_id(DEFAULT_PARAMS):#010x}"
    assert got_area == expected_sys_id(AREA_PARAMS), \
        f"area SYS_ID {got_area:#010x} != {expected_sys_id(AREA_PARAMS):#010x}"
    assert got_speed == expected_sys_id(SPEED_PARAMS), \
        f"speed SYS_ID {got_speed:#010x} != {expected_sys_id(SPEED_PARAMS):#010x}"
    for name, v in [("area", got_area), ("speed", got_speed), ("default", got_default)]:
        assert (v >> 17) & 0x7F == 0, f"{name}: reserved bits [23:17] not 0"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_back_to_back(dut):
    """8. A continuous stream of accepted requests each produces exactly one
    rsp_valid the following cycle (pulses neither merge nor drop)."""
    await setup(dut)
    reqs = [ADDR_SYS_ID, ADDR_SPI_DIV, 0x00, 0x14, 0x28, ADDR_SYS_ID]
    expected = [DEFAULT_SYS_ID, DEFAULT_PARAMS['SPI_CLK_DIV_RST'],
                MOCK_UART_RDATA, MOCK_I2C_RDATA, 0, DEFAULT_SYS_ID]
    got = []
    for addr in reqs:
        dut.req_valid.value = 1
        dut.req_we.value = 0
        dut.req_addr.value = addr
        await RisingEdge(dut.clk)      # this edge accepts the request on the bus
        await Timer(1, unit='ns')
        got.append((int(dut.rsp_valid.value), int(dut.rsp_rdata.value)))
        assert int(dut.req_ready.value) == 1, "req_ready dropped during stream"
    dut.req_valid.value = 0
    await RisingEdge(dut.clk)
    await Timer(1, unit='ns')
    assert int(dut.rsp_valid.value) == 0, "rsp_valid stuck high after stream"

    for i, ((rv, rd), exp) in enumerate(zip(got, expected)):
        assert rv == 1, f"stream[{i}] ({reqs[i]:#04x}): rsp_valid not set"
        assert rd == exp, \
            f"stream[{i}] ({reqs[i]:#04x}): rsp_rdata {rd:#x} != {exp:#x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_idle_no_response(dut):
    """9. With req_valid low, rsp_valid stays low and no strobe pulses."""
    await setup(dut)
    dut.req_valid.value = 0
    for _ in range(6):
        await RisingEdge(dut.clk)
        await Timer(1, unit='ns')
        assert int(dut.rsp_valid.value) == 0, "rsp_valid pulsed while idle"
        assert int(dut.uart_access.value) == 0, "uart_access pulsed while idle"
        assert int(dut.i2c_access.value) == 0, "i2c_access pulsed while idle"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_random_cross_check(dut):
    """10. Random discrete accesses scoreboarded against the Python model,
    tracking SPI_DIV state across writes."""
    await setup(dut)
    rng = random.Random(0xC0FFEE)
    spi_div = DEFAULT_PARAMS['SPI_CLK_DIV_RST']
    for _ in range(300):
        addr = rng.randint(0, 0xFF)
        we = rng.randint(0, 1)
        wdata = rng.randint(0, 0xFFFF_FFFF)
        uart_rd = rng.randint(0, 0xFFFF_FFFF)
        i2c_rd = rng.randint(0, 0xFFFF_FFFF)
        dut.uart_rdata.value = uart_rd
        dut.i2c_rdata.value = i2c_rd

        exp_uart, exp_i2c, exp_rdata = ref_decode(
            addr, uart_rd, i2c_rd, spi_div, DEFAULT_SYS_ID)

        obs = await bus_access(dut, addr, we, wdata)

        assert obs['req_ready'] == 1, "req_ready not 1"
        assert obs['uart_access'] == exp_uart, \
            f"addr {addr:#04x}: uart_access {obs['uart_access']} != {exp_uart}"
        assert obs['i2c_access'] == exp_i2c, \
            f"addr {addr:#04x}: i2c_access {obs['i2c_access']} != {exp_i2c}"
        assert obs['rsp_valid'] == 1, f"addr {addr:#04x}: rsp_valid not pulsed"
        assert obs['rsp_rdata'] == exp_rdata, \
            f"addr {addr:#04x} we={we}: rsp_rdata {obs['rsp_rdata']:#x} != {exp_rdata:#x}"

        # apply SPI_DIV write side-effect to the model (clamp 0 -> 1)
        if we and (addr >> 4) == REGION_SPI and (addr & 0xF) == (ADDR_SPI_DIV & 0xF):
            v = wdata & 0xFF
            spi_div = 1 if v == 0 else v
    await ClockCycles(dut.clk, 1)
