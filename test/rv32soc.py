# SPDX-License-Identifier: Apache-2.0
#
# Shared harness for the soc_top integration bench (test_soc_top.py).
#
# Two reusable pieces, kept in one place so the SoC bench and any later
# system-level bench can share them:
#   1. A minimal RV32 instruction encoder (same encoding proven in
#      test_cpu_core.py) plus a tiny "assemble a list of words" helper.
#   2. The SpiMemSlave SPI mode-0 memory-slave model (bit-level FSM per chip
#      select, backed by a byte dict) from test_spi_mem_ctrl.py, attached to a
#      soc_top DUT's *physical* SPI pins. It holds the program image in the code
#      region and serves the data region as SRAM.
#
# Nothing here touches the existing verified benches; the shared logic is copied
# rather than imported so those files stay frozen.

import cocotb
from cocotb.triggers import RisingEdge, FallingEdge, Edge, First, Timer, ClockCycles

MASK32 = 0xFFFF_FFFF


def sgn(v):
    v &= MASK32
    return v - 0x1_0000_0000 if v & 0x8000_0000 else v


# ===========================================================================
# RV32 instruction encoders (mirrors test_cpu_core.py).
# ===========================================================================
OP, OPIMM, LOAD, STORE = 0x33, 0x13, 0x03, 0x23
BRANCH, JAL, JALR, LUI, AUIPC = 0x63, 0x6F, 0x67, 0x37, 0x17
SYSTEM, MISCMEM = 0x73, 0x0F

# branch funct3
BEQ, BNE, BLT, BGE, BLTU, BGEU = 0x0, 0x1, 0x4, 0x5, 0x6, 0x7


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
def andi(rd, rs1, imm): return iop("andi", rd, rs1, imm)
def ori(rd, rs1, imm): return iop("ori", rd, rs1, imm)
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
def illegal(): return 0x00000000       # opcode 0 -> illegal (halt)


def prog(insns, base=0):
    """List of instruction words -> {byte-address: word}, 4 bytes apart."""
    return {(base + 4 * i) & MASK32: w for i, w in enumerate(insns)}


# ===========================================================================
# Memory-region model shared with the RTL address decode (arch §5.1).
# ===========================================================================
CODE_BASE = 0x0000_0000        # region 00
DATA_BASE = 0x4000_0000        # region 01
PERIPH_BASE = 0x8000_0000      # region 10
RESERVED_BASE = 0xC000_0000    # region 11

# Peripheral register offsets (arch §6).
UART_DATA, UART_STATUS, UART_DIV = 0x00, 0x04, 0x08
I2C_CMD, I2C_STATUS, I2C_DATA, I2C_DIV = 0x10, 0x14, 0x18, 0x1C
SPI_DIV_OFF, SYS_ID_OFF = 0x20, 0x24

# I2C command codes (I2C_CMD[10:8]) and status bits (mirrors test_i2c_master.py).
I2C_START, I2C_WRITE, I2C_READ_ACK, I2C_READ_NACK, I2C_STOP = 0, 1, 2, 3, 4
I2C_ST_BUSY, I2C_ST_NACK = 0, 1              # I2C_STATUS bit positions

# Data addresses used for signatures live above the largest program so that in
# RAM_ONLY (where addr[31:30] is dropped and code+data share one SPI chip) they
# never alias code. 0x400 bytes = up to 256 instructions of headroom.
SIG_BASE = DATA_BASE + 0x400


def _cs_for(busaddr, mem_config):
    """Chip select the controller drives for a bus address (arch §5.2)."""
    region = (busaddr >> 30) & 0x3
    if region == 0:              # code -> CS0 in both configs
        return 0
    if region == 1:              # data -> CS1 (FLASH_RAM) / CS0 (RAM_ONLY)
        return 1 if mem_config == "FLASH_RAM" else 0
    raise ValueError(f"address 0x{busaddr:08X} is not a memory region")


def preload_program(slave, program, mem_config):
    """Load a {byte-address: word} program image into the slave's code chip."""
    for addr, word in program.items():
        cs = _cs_for(addr, mem_config)
        spi = addr & 0xFFFFFF
        slave.preload_word(cs, spi, word)


def read_data_word(slave, busaddr, mem_config):
    """Little-endian word the CPU would have stored at a data-region address."""
    cs = _cs_for(busaddr, mem_config)
    spi = busaddr & 0xFFFFFF
    val = 0
    for i in range(4):
        val |= slave.get(cs, spi + i) << (8 * i)
    return val


# ===========================================================================
# SpiMemSlave: SPI mode-0 memory slave (copied from test_spi_mem_ctrl.py).
# ===========================================================================
CMD_READ = 0x03
CMD_WRITE = 0x02


class SpiPort:
    """Bundles one soc_top DUT's physical SPI pins by prefix (e.g. 'a_')."""
    _FIELDS = ["sck", "mosi", "miso", "cs0_n", "cs1_n"]

    def __init__(self, dut, prefix):
        self.clk = dut.clk
        for f in self._FIELDS:
            setattr(self, f, getattr(dut, prefix + f))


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
    """Model one CS-low span on chip `cs`. Sample MOSI on rising SCK, drive MISO
    on falling SCK (mode 0, MSB first). byte 0 = opcode, 1..3 = address, 4+ =
    data with auto-incrementing address (a held-CS burst just keeps flowing)."""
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
        await Timer(1, unit="ns")
        if int(cs_sig.value) == 1:
            break
        if int(port.sck.value) == 1:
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
            next_rise = rise_count + 1
            if opcode == CMD_READ and next_rise >= 33:
                dbit = next_rise - 33
                byte_val = slave.get(cs, start_addr + (dbit // 8))
                port.miso.value = (byte_val >> (7 - (dbit % 8))) & 1

    slave.transactions.append(dict(cs=cs, opcode=opcode, addr=start_addr, ndata=ndata))


async def slave_loop(port, slave):
    """Wait for a CS to fall, model that transaction. Restarted per-test."""
    while True:
        await First(FallingEdge(port.cs0_n), FallingEdge(port.cs1_n))
        await Timer(1, unit="ns")
        if int(port.cs0_n.value) == 0:
            cs = 0
        elif int(port.cs1_n.value) == 0:
            cs = 1
        else:
            continue
        await run_transaction(port, slave, cs)


# ===========================================================================
# I2CSlave: open-drain I2C slave model (adapted from test_i2c_master.py).
#
# In soc_top_tb.v the two lines are a wired-AND: scl_i = ~(scl_oe | slave_scl_low),
# sda_i = ~(sda_oe | slave_sda_low). The slave reads the *_i lines and pulls via
# the per-DUT slave_*_low regs (bundled by I2cPort, like SpiPort). Attach one to
# the DUT under test and drive the master through MMIO from the program.
# ===========================================================================
class I2cPort:
    """Bundles one soc_top DUT's I2C pins by prefix (e.g. 'a_')."""
    def __init__(self, dut, prefix):
        self.clk = dut.clk
        self.scl_i = getattr(dut, prefix + "scl_i")
        self.sda_i = getattr(dut, prefix + "sda_i")
        self.slave_scl_low = getattr(dut, prefix + "slave_scl_low")
        self.slave_sda_low = getattr(dut, prefix + "slave_sda_low")


class I2CSlave:
    """Open-drain I2C slave. Drives port.slave_scl_low / port.slave_sda_low.

    ack:      ACK (True) or NACK (False) bytes it receives.
    tx_queue: bytes to return on reads (consumed in order).
    Observations: saw_start/saw_stop, rx_bytes (every received byte, addr+data),
    addr_bytes (first byte after each start), tx_bytes, master_acks (0=ACK,1=NACK).
    """

    def __init__(self, port, ack=True, tx_queue=None):
        self.port = port
        self.ack = ack
        self.tx_queue = list(tx_queue or [])
        self.saw_start = 0
        self.saw_stop = 0
        self.rx_bytes = []
        self.addr_bytes = []
        self.tx_bytes = []
        self.master_acks = []

    def _reset(self):
        self.mode = 'IDLE'          # IDLE / RX (slave receives) / TX (slave sends)
        self.n = 0                  # bits clocked in the current byte (0..8)
        self.shift = 0
        self.first_byte = False
        self.byte_done = False
        self.rw = 0
        self.tx_shift = 0
        self.port.slave_sda_low.value = 0
        self.port.slave_scl_low.value = 0

    def _load_tx(self):
        b = self.tx_queue.pop(0) if self.tx_queue else 0xFF
        self.tx_shift = b & 0xFF
        self.tx_bytes.append(self.tx_shift)

    def _drive_bit(self):
        """Set SDA for the upcoming SCL-high period, given mode and bit index."""
        if self.mode == 'RX':
            if self.n < 8:
                self.port.slave_sda_low.value = 0           # release; master drives data
            else:                                           # ack clock
                self.port.slave_sda_low.value = 1 if self.ack else 0
        elif self.mode == 'TX':
            if self.n < 8:
                bit = (self.tx_shift >> (7 - self.n)) & 1
                self.port.slave_sda_low.value = 0 if bit else 1  # drive low for a 0
            else:                                           # ack clock: master drives
                self.port.slave_sda_low.value = 0

    def _on_rising(self, sda):
        """A bit is clocked (SCL just went high)."""
        if self.n < 8:
            if self.mode == 'RX':
                self.shift = ((self.shift << 1) | sda) & 0xFF
            self.n += 1
            if self.n == 8 and self.mode == 'RX':
                self.rx_bytes.append(self.shift)
                if self.first_byte:
                    self.addr_bytes.append(self.shift)
                    self.rw = self.shift & 1
        elif self.n == 8:                                   # ack clock
            if self.mode == 'TX':
                self.master_acks.append(sda)                # 0 = ACK, 1 = NACK
            self.byte_done = True

    def _on_falling(self):
        """SCL just went low: finish a byte if due, then set up the next bit."""
        if self.byte_done:
            self.byte_done = False
            self.first_byte = False
            self.n = 0
            self.shift = 0
            if self.mode == 'RX' and self.rw == 1:
                self.mode = 'TX'                            # address said read
                self._load_tx()
            elif self.mode == 'TX':
                if self.master_acks and self.master_acks[-1] == 0:
                    self._load_tx()                         # master ACKed: more bytes
                else:
                    self.mode = 'IDLE'                      # NACK: end of read
                    self.port.slave_sda_low.value = 0
                    return
        self._drive_bit()

    async def run(self):
        self._reset()
        prev_scl = int(self.port.scl_i.value)
        prev_sda = int(self.port.sda_i.value)
        while True:
            await First(Edge(self.port.scl_i), Edge(self.port.sda_i))
            scl = int(self.port.scl_i.value)
            sda = int(self.port.sda_i.value)
            scl_rose = prev_scl == 0 and scl == 1
            scl_fell = prev_scl == 1 and scl == 0
            sda_fell = prev_sda == 1 and sda == 0
            sda_rose = prev_sda == 0 and sda == 1

            # START / STOP: an SDA transition while SCL is high.
            if scl == 1 and (sda_fell or sda_rose):
                if sda_fell:
                    self.saw_start += 1
                    self.mode = 'RX'
                    self.n = 0
                    self.shift = 0
                    self.first_byte = True
                    self.byte_done = False
                    self.port.slave_sda_low.value = 0
                else:
                    self.saw_stop += 1
                    self._reset()
                prev_scl, prev_sda = scl, sda
                continue

            if self.mode != 'IDLE':
                if scl_rose:
                    self._on_rising(sda)
                if scl_fell:
                    self._on_falling()
            prev_scl, prev_sda = scl, sda


# ===========================================================================
# DUT descriptors — one per soc_top instance in test_modules/soc_top_tb.v.
# ===========================================================================
class Dut:
    def __init__(self, prefix, mem_config, subword, cached=False, name="",
                 core_arch="MULTICYCLE", prefetch_depth=2, lsq_depth=2):
        self.p = prefix
        self.mem_config = mem_config
        self.subword = subword
        self.cached = cached
        self.name = name or prefix.rstrip("_")
        self.core_arch = core_arch
        self.prefetch_depth = prefetch_depth
        self.lsq_depth = lsq_depth


# The build matrix sweeps prefetch/LSQ depth × caches-off/on × core arch, plus
# two orthogonal-axis builds (RAM_ONLY `r`, subword-disabled `s`). "Caches on"
# always means the current cached preset: 256 B / 2-way / 8 B block /
# WRITEALLOCATE (the params expected_sys_id fingerprints). Multicycle builds use
# OPT_GOAL=AREA, pipeline builds OPT_GOAL=SPEED (set in the tb; not fingerprinted).
DUTS = {
    # ---- orthogonal-axis builds (outside the pf/lsq/cache/arch sweep) --------
    "r": Dut("r_", "RAM_ONLY", subword=True, name="ram_only"),
    "s": Dut("s_", "FLASH_RAM", subword=False, name="subword_off"),

    # ---- multicycle sweep: pf/lsq depth {0,2,4} × caches {off, on} -----------
    "m0":  Dut("m0_",  "FLASH_RAM", subword=True, name="mc_pf0",
               prefetch_depth=0, lsq_depth=0),
    "m0c": Dut("m0c_", "FLASH_RAM", subword=True, cached=True, name="mc_pf0_cached",
               prefetch_depth=0, lsq_depth=0),
    "a":   Dut("a_",   "FLASH_RAM", subword=True, name="mc_pf2"),          # pf2/lsq2 off
    "c":   Dut("c_",   "FLASH_RAM", subword=True, cached=True, name="mc_pf2_cached"),
    "m4":  Dut("m4_",  "FLASH_RAM", subword=True, name="mc_pf4",
               prefetch_depth=4, lsq_depth=4),
    "m4c": Dut("m4c_", "FLASH_RAM", subword=True, cached=True, name="mc_pf4_cached",
               prefetch_depth=4, lsq_depth=4),

    # ---- pipeline sweep: pf/lsq depth {4,8} × caches {off, on} ---------------
    "pl4":  Dut("pl4_",  "FLASH_RAM", subword=True, name="pl_pf4",
                core_arch="PIPELINED", prefetch_depth=4, lsq_depth=4),
    "pl4c": Dut("pl4c_", "FLASH_RAM", subword=True, cached=True, name="pl_pf4_cached",
                core_arch="PIPELINED", prefetch_depth=4, lsq_depth=4),
    "pl8":  Dut("pl8_",  "FLASH_RAM", subword=True, name="pl_pf8",
                core_arch="PIPELINED", prefetch_depth=8, lsq_depth=8),
    # arch §3 speed-build preset: pipelined core + deep FIFOs + both caches.
    "p":    Dut("p_",    "FLASH_RAM", subword=True, cached=True, name="speed",
                core_arch="PIPELINED", prefetch_depth=8, lsq_depth=8),
}


# ===========================================================================
# Expected SYS_ID fingerprint (arch §6) for a DUT descriptor.
# ===========================================================================
def _depth_enc(depth):
    return {0: 0, 2: 1, 4: 2, 8: 3}[depth]         # PREFETCH_DEPTH / LSQ_DEPTH enc


def expected_sys_id(dut, version=1):
    fp = 0
    fp |= (1 if dut.core_arch == "PIPELINED" else 0) << 0  # CORE_ARCH_PIPE
    fp |= (1 if dut.subword else 0) << 1           # ENABLE_SUBWORD
    fp |= (1 if dut.mem_config == "FLASH_RAM" else 0) << 2  # MEM_CONFIG
    fp |= 1 << 3                                    # LSQ_FORWARD (default 1)
    if dut.cached:
        fp |= 1 << 4                                # DCACHE_WRITEALLOC
        fp |= 1 << 5                                # CACHE_2WAY
        fp |= 1 << 6                                # CACHE_BLOCK8
    fp |= _depth_enc(dut.prefetch_depth) << 7       # PREFETCH_DEPTH_ENC
    fp |= _depth_enc(dut.lsq_depth) << 9            # LSQ_DEPTH_ENC
    if dut.cached:
        fp |= 4 << 11                               # ICACHE_SIZE_ENC=4 (256)
        fp |= 4 << 14                               # DCACHE_SIZE_ENC=4 (256)
    # mem-tech fields are 0 (FLIPFLOP); bit[23] reserved 0
    return ((version & 0xFF) << 24) | (fp & 0xFFFFFF)


# ===========================================================================
# Run helpers.
# ===========================================================================
CLK_NS = 10


async def start_clock(dut):
    from cocotb.clock import Clock
    cocotb.start_soon(Clock(dut.clk, CLK_NS, unit="ns").start())


async def idle_and_reset(dut):
    """Start clock, idle every DUT's Python-driven inputs, assert shared reset."""
    await start_clock(dut)
    for d in DUTS.values():
        getattr(dut, d.p + "miso").value = 0
        # I2C lines idle high: release both open-drain pulls (scl_i/sda_i are the
        # wired-AND of master oe and these, computed in the tb).
        getattr(dut, d.p + "slave_scl_low").value = 0
        getattr(dut, d.p + "slave_sda_low").value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 5)


async def launch(dut, dsel, program):
    """Attach a fresh slave to DUT `dsel`, preload `program`, release reset.
    Returns (Dut descriptor, SpiMemSlave). Reset is shared: other DUTs, having
    no program, fetch 0x00000000 (illegal) and quiesce in HALTED."""
    d = DUTS[dsel]
    slave = SpiMemSlave()
    preload_program(slave, program, d.mem_config)
    port = SpiPort(dut, d.p)
    cocotb.start_soon(slave_loop(port, slave))
    dut.rst_n.value = 1
    return d, slave


async def wait_halt(dut, dsel, timeout=200_000):
    """Wait for DUT `dsel`'s halted pin. Returns True on halt, False on timeout."""
    halted = getattr(dut, DUTS[dsel].p + "halted")
    for _ in range(timeout):
        await RisingEdge(dut.clk)
        await Timer(1, unit="ns")
        if int(halted.value) == 1:
            return True
    return False
