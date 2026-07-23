# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/cache/dcache.v — the write-through optional data cache
# (docs/architecture.md §5.4), with its shared cache_mem.v storage submodule.
#
# test_modules/dcache_tb.v instantiates four DUTs, reachable by signal prefix:
#   wt_ (32B/1-way/4B, WRITETHROUGH),  wa_ (32B/1-way/4B, WRITEALLOCATE),
#   l8_ (64B/2-way/8B, WRITEALLOCATE), bp_ (bypass).
# This module plays *both* neighbours of the DUT (docs/verification/dcache.md):
#
#   - Upstream master — drives req_*/abort like the LSQ, single outstanding:
#     assert a request (load or sub-word store), wait for req_ready, then for the
#     rsp_valid pulse (load data, or write-complete); capture rsp_rdata.
#   - Downstream §5.1 slave (dslave) — autonomous, models byte-addressable SPI
#     memory behind the arbiter: grants d_req_ready, returns d_rsp_rdata for
#     reads (LSB-aligned per size) after a latency, *applies* stores to its
#     backing memory byte-accurately, and logs every accepted downstream request
#     (addr, we, size, wdata, atomic).
#
# A Python RefDCache mirrors each DUT's geometry (sets/ways/valid/LRU + victim
# policy) AND its store path (write-through, both miss policies, RMW line update,
# sub-word lanes) to predict hit/miss, the returned word, and the downstream
# request sequence. mem(addr) is a recognizable function of the address.
#
# Repo cocotb rules: the clock is restarted per test in setup(); the autonomous
# dslave is retired in setup()/finish() so no start_soon writer is live in the
# return delta; every test ends with an unconditional trailing await (finish()).
#
# See docs/verification/dcache.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

MASK32 = 0xFFFF_FFFF

# Sizes (§5.1): 00=byte, 01=half, 10=word.
SZ_B, SZ_H, SZ_W = 0, 1, 2
NBYTES = {SZ_B: 1, SZ_H: 2, SZ_W: 4}
LANE_MASK = {SZ_B: 0x0000_00FF, SZ_H: 0x0000_FFFF, SZ_W: 0xFFFF_FFFF}

# prefix -> (DCACHE_SIZE, CACHE_WAYS, CACHE_BLOCK, policy); size 0 marks bypass.
GEO = {
    "wt_": (32, 1, 4, "WRITETHROUGH"),
    "wa_": (32, 1, 4, "WRITEALLOCATE"),
    "l8_": (64, 2, 8, "WRITEALLOCATE"),
    "bp_": (0, 0, 0, "WRITETHROUGH"),
}


def default_word(addr):
    """Backing-memory word at a word address — distinct from the address itself."""
    return ((addr & ~3) ^ 0xC0DE_0000) & MASK32


def V(sig):
    return int(sig.value)


# --- sub-word lanes, mirroring dcache.v's extract()/merge_word() (§4.1/§5.1) ---
def extract(word, ba, size):
    """LSB-align the addressed byte/half and zero the unused upper lanes."""
    return (word >> (ba * 8)) & LANE_MASK[size]


def merge(oldw, wdata, size, ba):
    """Overwrite only the addressed bytes of oldw with LSB-aligned wdata."""
    be = ((1 << NBYTES[size]) - 1) << ba          # byte-enable, in byte lanes
    bmask = 0
    for b in range(4):
        if be & (1 << b):
            bmask |= 0xFF << (b * 8)
    shifted = (wdata << (ba * 8)) & MASK32
    return ((oldw & ~bmask) | (shifted & bmask)) & MASK32


# ---------------------------------------------------------------------------
# Mem: mutable, byte-addressable word store behind the downstream slave.
# ---------------------------------------------------------------------------
class Mem:
    def __init__(self):
        self.ov = {}

    def read(self, addr):
        a = addr & ~3
        return self.ov.get(a, default_word(a))

    def store(self, addr, size, wdata):
        """Apply a sub-word, LSB-aligned store byte-accurately."""
        a = addr & ~3
        self.ov[a] = merge(self.read(a), wdata & MASK32, size, addr & 3)


# ---------------------------------------------------------------------------
# A downstream request as logged by the slave / predicted by the model.
# (addr, we, size, wdata, atomic) — matches dcache.v's d_req_* outputs:
#   fill read : (word_addr, 0, SZ_W, 0, atomic)
#   store post: (byte_addr, 1, size, wdata, 0)
# ---------------------------------------------------------------------------
def fill_req(addr, atomic):
    return (addr & MASK32, 0, SZ_W, 0, atomic)


def store_req(addr, size, wdata):
    return (addr & MASK32, 1, size, wdata & MASK32, 0)


# ---------------------------------------------------------------------------
# RefDCache: golden model of geometry, replacement, and the store path.
# ---------------------------------------------------------------------------
def _log2(n):
    return n.bit_length() - 1


class RefDCache:
    def __init__(self, size, ways, block, policy):
        self.ways = ways
        self.block = block
        self.sets = size // (ways * block)
        self.wpl = block // 4
        self.offw = _log2(block)
        self.idxw = _log2(self.sets)
        self.alloc = (policy == "WRITEALLOCATE")
        self.reset()

    def reset(self):
        self.tags = [[None] * self.ways for _ in range(self.sets)]
        self.data = [[None] * self.ways for _ in range(self.sets)]
        self.lru = [0] * self.sets

    def index(self, a):
        return (a >> self.offw) & (self.sets - 1)

    def tag(self, a):
        return a >> (self.offw + self.idxw)

    def line_base(self, a):
        return a & ~(self.block - 1)

    def word_sel(self, a):
        return (a >> 2) & (self.wpl - 1)

    def _touch(self, s, w):
        if self.ways == 2:
            self.lru[s] = w ^ 1        # the other way becomes the next victim (~w)

    def _find(self, s, t):
        for w in range(self.ways):
            if self.tags[s][w] == t:
                return w
        return None

    def _victim(self, s):
        return next((w for w in range(self.ways) if self.tags[s][w] is None),
                    self.lru[s])

    def _fill(self, addr, mem):
        """Fill a victim line from memory; return (victim way, filled line list,
        fill dreqs). Does not merge any store."""
        s = self.index(addr)
        victim = self._victim(s)
        base = self.line_base(addr)
        line, dreqs = [], []
        for b in range(self.wpl):
            wa = base + 4 * b
            line.append(mem.read(wa))
            dreqs.append(fill_req(wa, 1 if b != self.wpl - 1 else 0))
        return victim, line, dreqs

    def load(self, addr, size, mem):
        """Return (hit, data, dreqs) for a load."""
        s, t = self.index(addr), self.tag(addr)
        ba, wsel = addr & 3, self.word_sel(addr)
        w = self._find(s, t)
        if w is not None:
            self._touch(s, w)
            return True, extract(self.data[s][w][wsel], ba, size), []
        victim, line, dreqs = self._fill(addr, mem)
        self.tags[s][victim] = t
        self.data[s][victim] = line
        self._touch(s, victim)
        return False, extract(line[wsel], ba, size), dreqs

    def store(self, addr, size, wdata, mem):
        """Return (hit, dreqs, mem_word_after) for a store. Updates the cache
        model (RMW on hit / merge-on-fill for write-allocate) but does NOT write
        mem — the dslave applies the real DUT post; mem_word_after is what the
        backing word must then equal (write-through)."""
        s, t = self.index(addr), self.tag(addr)
        ba, wsel = addr & 3, self.word_sel(addr)
        mem_after = merge(mem.read(addr), wdata, size, ba)
        post = store_req(addr, size, wdata)

        w = self._find(s, t)
        if w is not None:                                   # store hit: RMW + post
            self.data[s][w][wsel] = merge(self.data[s][w][wsel], wdata, size, ba)
            self._touch(s, w)
            return True, [post], mem_after

        if self.alloc:                                      # write-allocate miss
            victim, line, dreqs = self._fill(addr, mem)
            line[wsel] = merge(line[wsel], wdata, size, ba)
            self.tags[s][victim] = t
            self.data[s][victim] = line
            self._touch(s, victim)
            return False, dreqs + [post], mem_after

        return False, [post], mem_after                     # write-through miss


# ---------------------------------------------------------------------------
# DC: binding to one DUT's prefixed signals + its models (mem, log, ref).
# ---------------------------------------------------------------------------
class DC:
    def __init__(self, dut, pfx):
        self.dut = dut
        self.clk = dut.clk
        self.pfx = pfx
        self.size, self.ways, self.block, self.policy = GEO[pfx]
        self.bypass = (self.size == 0)
        self.mem = Mem()
        self.log = []
        self.ref = None if self.bypass else RefDCache(
            self.size, self.ways, self.block, self.policy)

    def s(self, name):
        return getattr(self.dut, self.pfx + name)

    # --- upstream master drive ---
    def drive_req(self, valid=0, addr=0, we=0, size=SZ_W, wdata=0):
        self.s("req_valid").value = valid
        self.s("req_addr").value = addr & MASK32
        self.s("req_we").value = we
        self.s("req_size").value = size
        self.s("req_wdata").value = wdata & MASK32

    def set_abort(self, v):
        self.s("abort").value = v

    # --- downstream slave drive ---
    def drive_dbus(self, req_ready=0, rsp_valid=0, rsp_data=0):
        self.s("d_req_ready").value = req_ready
        self.s("d_rsp_valid").value = rsp_valid
        self.s("d_rsp_rdata").value = rsp_data & MASK32

    def idle(self):
        self.drive_req(0, 0)
        self.set_abort(0)
        self.drive_dbus(0, 0, 0)

    # --- observations ---
    @property
    def req_ready(self):
        return V(self.s("req_ready"))

    @property
    def rsp_valid(self):
        return V(self.s("rsp_valid"))

    @property
    def rsp_rdata(self):
        return V(self.s("rsp_rdata"))

    @property
    def d_req_valid(self):
        return V(self.s("d_req_valid"))

    @property
    def d_req_addr(self):
        return V(self.s("d_req_addr"))

    @property
    def d_req_we(self):
        return V(self.s("d_req_we"))

    @property
    def d_req_size(self):
        return V(self.s("d_req_size"))

    @property
    def d_req_wdata(self):
        return V(self.s("d_req_wdata"))

    @property
    def d_req_atomic(self):
        return V(self.s("d_req_atomic"))

    @property
    def d_abort(self):
        return V(self.s("d_abort"))

    # --- one upstream transaction (single outstanding); returns (rdata, dreqs) ---
    async def _txn(self, addr, we, size, wdata, resp_timeout=2000):
        before = len(self.log)
        await FallingEdge(self.clk)
        self.drive_req(valid=1, addr=addr, we=we, size=size, wdata=wdata)
        # Hold the request until req_ready is seen; accept fires the next rising.
        for _ in range(resp_timeout):
            await Timer(1, "ns")
            if self.req_ready:
                break
            await FallingEdge(self.clk)
        else:
            raise AssertionError(f"{self.pfx}txn 0x{addr:08x}: never accepted")
        await RisingEdge(self.clk)              # accept
        await FallingEdge(self.clk)
        self.drive_req(valid=0)
        # Wait for the one-cycle upstream response pulse.
        for _ in range(resp_timeout):
            await Timer(1, "ns")
            if self.rsp_valid:
                return self.rsp_rdata, self.log[before:]
            await FallingEdge(self.clk)
        raise AssertionError(f"{self.pfx}txn 0x{addr:08x}: no response")

    async def load(self, addr, size=SZ_W):
        data, dreqs = await self._txn(addr, 0, size, 0)
        return data, dreqs

    async def store(self, addr, size, wdata):
        _, dreqs = await self._txn(addr, 1, size, wdata)
        return dreqs


# ---------------------------------------------------------------------------
# dslave: autonomous downstream §5.1 slave. Samples the DUT's request outputs at
# the falling edge (registered/settled) and drives its response inputs there too,
# so accept/response land cleanly on the following rising edge. Applies stores to
# backing memory at accept; logs each accepted request.
# ---------------------------------------------------------------------------
async def dslave(dc, accept_lat=0, rsp_lat=2, jitter=False):
    dc.drive_dbus(0, 0, 0)
    cnt = 0            # response countdown (0 = idle)
    pend = None        # captured (addr, we, size) of the in-flight request
    acc_wait = accept_lat
    while True:
        await FallingEdge(dc.clk)
        req_ready = rsp_valid = 0
        rsp_data = 0
        if cnt > 0:
            cnt -= 1
            if cnt == 0:
                rsp_valid = 1
                if not pend[1]:                     # read: LSB-aligned per size
                    rsp_data = extract(dc.mem.read(pend[0]), pend[0] & 3, pend[2])
        elif dc.d_req_valid:
            if acc_wait > 0:
                acc_wait -= 1
            else:
                req_ready = 1
                addr, we = dc.d_req_addr, dc.d_req_we
                size, wdata, atomic = dc.d_req_size, dc.d_req_wdata, dc.d_req_atomic
                dc.log.append((addr, we, size, wdata, atomic))
                if we:
                    dc.mem.store(addr, size, wdata)
                pend = (addr, we, size)
                cnt = random.randint(1, 3) if jitter else rsp_lat
                acc_wait = random.randint(0, 2) if jitter else accept_lat
        else:
            acc_wait = accept_lat
        dc.drive_dbus(req_ready, rsp_valid, rsp_data)


# ---------------------------------------------------------------------------
# Per-test lifecycle. One autonomous dslave alive at a time (teardown safety).
# ---------------------------------------------------------------------------
_slave = None


async def setup(dut, pfx, accept_lat=0, rsp_lat=2, jitter=False):
    """Restart the clock, idle every DUT, reset, and start the dslave bound to
    the targeted DUT. Returns a fresh DC (fresh mem/log/ref)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in GEO:
        DC(dut, p).idle()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)
    dc = DC(dut, pfx)
    _slave = cocotb.start_soon(dslave(dc, accept_lat, rsp_lat, jitter))
    await ClockCycles(dut.clk, 1)
    return dc


async def finish(dut):
    """Unconditional end-of-test await; retire the slave first (FST teardown)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    await ClockCycles(dut.clk, 2)


async def do_reset(dc):
    """Pulse rst_n (shared across DUTs) and reset the reference model."""
    await FallingEdge(dc.clk)
    dc.dut.rst_n.value = 0
    await ClockCycles(dc.clk, 3)
    dc.dut.rst_n.value = 1
    await ClockCycles(dc.clk, 2)
    dc.ref.reset()


async def check_load(dc, addr, size=SZ_W, expect_hit=None):
    """Load addr and cross-check data + downstream-request pattern against the
    model. Optionally assert the intended hit/miss."""
    exp_hit, exp_data, exp_dreqs = dc.ref.load(addr, size, dc.mem)
    data, dreqs = await dc.load(addr, size)
    assert data == exp_data, (
        f"{dc.pfx}LD 0x{addr:08x}/{size}: data 0x{data:08x} != 0x{exp_data:08x}")
    assert dreqs == exp_dreqs, (
        f"{dc.pfx}LD 0x{addr:08x}: downstream {dreqs} != {exp_dreqs}")
    if expect_hit is not None:
        assert exp_hit == expect_hit, (
            f"{dc.pfx}LD 0x{addr:08x}: model hit={exp_hit}, expected {expect_hit}")
    return exp_hit


async def check_store(dc, addr, size, wdata, expect_hit=None):
    """Store to addr and cross-check the downstream-request pattern and that the
    write reached backing memory (write-through)."""
    exp_hit, exp_dreqs, exp_mem = dc.ref.store(addr, size, wdata, dc.mem)
    dreqs = await dc.store(addr, size, wdata)
    assert dreqs == exp_dreqs, (
        f"{dc.pfx}ST 0x{addr:08x}/{size}: downstream {dreqs} != {exp_dreqs}")
    got = dc.mem.read(addr)
    assert got == exp_mem, (
        f"{dc.pfx}ST 0x{addr:08x}: mem 0x{got:08x} != 0x{exp_mem:08x}")
    if expect_hit is not None:
        assert exp_hit == expect_hit, (
            f"{dc.pfx}ST 0x{addr:08x}: model hit={exp_hit}, expected {expect_hit}")
    return exp_hit


# ===========================================================================
# Directed tests
# ===========================================================================

@cocotb.test()
async def test_cold_miss_then_hit(dut):
    """Scenario 1: a cold load misses (issues the fill), a reload hits with no
    downstream traffic."""
    for pfx in ("wt_", "wa_", "l8_"):
        dc = await setup(dut, pfx)
        await check_load(dc, 0x40, expect_hit=False)
        await check_load(dc, 0x40, expect_hit=True)
    await finish(dut)


@cocotb.test()
async def test_line_fill_word_select(dut):
    """Scenario 2 (l8_, 2 words/line): the base-word miss fills the whole line;
    the sibling word then hits and returns its own data."""
    dc = await setup(dut, "l8_")
    await check_load(dc, 0x40, expect_hit=False)     # fills words 0x40 and 0x44
    await check_load(dc, 0x44, expect_hit=True)      # sibling word: hit
    await finish(dut)


@cocotb.test()
async def test_atomic_fill_beats(dut):
    """Scenario 3: a 2-word (l8_) fill issues beats to base then base+4 with
    d_req_atomic = 1,0; a single-word (wt_) fill carries a lone atomic=0 beat."""
    dc = await setup(dut, "l8_")
    _, dreqs = await dc.load(0x40)
    assert dreqs == [fill_req(0x40, 1), fill_req(0x44, 0)], f"l8_ fill beats {dreqs}"

    dc = await setup(dut, "wt_")
    _, dreqs = await dc.load(0x40)
    assert dreqs == [fill_req(0x40, 0)], f"wt_ fill beats {dreqs}"
    await finish(dut)


@cocotb.test()
async def test_store_hit_update_and_writethrough(dut):
    """Scenario 4: preload a line, store to it — one downstream store post, memory
    updated, and a subsequent load hits and sees the new value (line RMW-updated,
    no further downstream traffic)."""
    for pfx in ("wt_", "wa_", "l8_"):
        dc = await setup(dut, pfx)
        await check_load(dc, 0x40, expect_hit=False)          # cache the line
        await check_store(dc, 0x40, SZ_W, 0x1234_5678, expect_hit=True)
        await check_load(dc, 0x40, expect_hit=True)           # new value, no dreq
        assert dc.mem.read(0x40) == 0x1234_5678
    await finish(dut)


@cocotb.test()
async def test_store_miss_writethrough(dut):
    """Scenario 5 (wt_): a store miss posts to memory but does NOT allocate — a
    following load of the same address misses (issues a fill)."""
    dc = await setup(dut, "wt_")
    await check_store(dc, 0x40, SZ_W, 0xAABB_CCDD, expect_hit=False)
    assert dc.mem.read(0x40) == 0xAABB_CCDD
    await check_load(dc, 0x40, expect_hit=False)              # not allocated
    await finish(dut)


@cocotb.test()
async def test_store_miss_writeallocate(dut):
    """Scenario 6 (wa_, l8_): a store miss fills the line then posts; the address
    is allocated, so a following load hits and returns the stored value."""
    for pfx in ("wa_", "l8_"):
        dc = await setup(dut, pfx)
        hit = await check_store(dc, 0x40, SZ_W, 0x0BAD_F00D, expect_hit=False)
        assert not hit
        assert dc.mem.read(0x40) == 0x0BAD_F00D
        await check_load(dc, 0x40, expect_hit=True)           # allocated + merged
    await finish(dut)


@cocotb.test()
async def test_subword_store_rmw(dut):
    """Scenario 7: sub-word stores into a cached word touch only the addressed
    bytes, both in the cached line (seen via a later load) and in memory."""
    for pfx in ("wt_", "wa_", "l8_"):
        dc = await setup(dut, pfx)
        base = 0x40
        await check_load(dc, base, expect_hit=False)          # cache the word
        # Byte stores at each offset, then half stores at 0 and 2.
        await check_store(dc, base + 0, SZ_B, 0xA1, expect_hit=True)
        await check_store(dc, base + 1, SZ_B, 0xB2, expect_hit=True)
        await check_store(dc, base + 2, SZ_B, 0xC3, expect_hit=True)
        await check_store(dc, base + 3, SZ_B, 0xD4, expect_hit=True)
        await check_load(dc, base, SZ_W, expect_hit=True)     # whole word: D4C3B2A1 region
        await check_store(dc, base + 0, SZ_H, 0x5566, expect_hit=True)
        await check_store(dc, base + 2, SZ_H, 0x7788, expect_hit=True)
        # Sub-word loads read back the individual lanes.
        await check_load(dc, base + 1, SZ_B, expect_hit=True)
        await check_load(dc, base + 2, SZ_H, expect_hit=True)
    await finish(dut)


@cocotb.test()
async def test_subword_load_extract(dut):
    """Scenario 8: sub-word loads return the correct LSB-aligned bytes (unused
    upper lanes 0) on both a hit and a miss path, at every legal offset."""
    for pfx in ("wt_", "wa_", "l8_"):
        dc = await setup(dut, pfx)
        base = 0x40
        # Miss path: first touch of each offset that isn't yet cached.
        await check_load(dc, base + 0, SZ_B, expect_hit=False)   # fills the line
        await check_load(dc, base + 1, SZ_B, expect_hit=True)    # hit path
        await check_load(dc, base + 2, SZ_B, expect_hit=True)
        await check_load(dc, base + 3, SZ_B, expect_hit=True)
        await check_load(dc, base + 0, SZ_H, expect_hit=True)
        await check_load(dc, base + 2, SZ_H, expect_hit=True)
        await check_load(dc, base + 0, SZ_W, expect_hit=True)
    await finish(dut)


@cocotb.test()
async def test_dm_conflict(dut):
    """Scenario 9 (wt_): B evicts A in the same set; reloading A misses again."""
    dc = await setup(dut, "wt_")
    A, B = 0x00, 0x20                            # same set 0, different tags
    assert dc.ref.index(A) == dc.ref.index(B) and dc.ref.tag(A) != dc.ref.tag(B)
    await check_load(dc, A, expect_hit=False)
    await check_load(dc, B, expect_hit=False)    # evicts A
    await check_load(dc, A, expect_hit=False)    # A gone: miss again
    await finish(dut)


@cocotb.test()
async def test_lru_eviction(dut):
    """Scenario 10 (l8_, 2-way): fill both ways with A,B; touch A (via a store hit)
    so B is LRU; C evicts B (not A). Confirms a store hit updates LRU."""
    dc = await setup(dut, "l8_")
    A, B, C = 0x000, 0x100, 0x200               # same set, three distinct tags
    idx = dc.ref.index
    assert idx(A) == idx(B) == idx(C)
    await check_load(dc, A, expect_hit=False)    # way0
    await check_load(dc, B, expect_hit=False)    # way1 (invalid-first)
    await check_store(dc, A, SZ_W, 0xCAFE_0001, expect_hit=True)  # touch A -> B is LRU
    await check_load(dc, C, expect_hit=False)    # evicts B (LRU way)
    await check_load(dc, A, expect_hit=True)     # A still resident (and updated)
    await check_load(dc, B, expect_hit=False)    # B was evicted
    await finish(dut)


@cocotb.test()
async def test_reset_clears(dut):
    """Scenario 11 (wa_): after caching several lines, a reset makes every
    subsequent load miss (valid mass-clear)."""
    dc = await setup(dut, "wa_")
    addrs = [0x00, 0x04, 0x08, 0x0C]            # distinct sets (DM, 4B block)
    for a in addrs:
        await check_load(dc, a)
    for a in addrs:                              # now resident: hits
        await check_load(dc, a, expect_hit=True)
    await do_reset(dc)
    for a in addrs:                              # cold again: all miss
        await check_load(dc, a, expect_hit=False)
    await finish(dut)


@cocotb.test()
async def test_abort_idle_propagates(dut):
    """Scenario 12a (l8_): while idle, d_abort mirrors the upstream abort (it tears
    down a held/idle downstream burst)."""
    dc = await setup(dut, "l8_")
    await check_load(dc, 0x40)                    # leave a line cached, DUT idle
    await FallingEdge(dc.clk)
    dc.set_abort(1)
    await Timer(1, "ns")
    assert dc.d_abort == 1, "idle abort should propagate to d_abort"
    dc.set_abort(0)
    await Timer(1, "ns")
    assert dc.d_abort == 0
    await finish(dut)


@cocotb.test()
async def test_abort_gated_during_fill(dut):
    """Scenario 12b (l8_): abort asserted mid-fill must NOT reach d_abort (it would
    break the atomic burst); the fill still completes with exactly one rsp."""
    dc = await setup(dut, "l8_", rsp_lat=2)
    await FallingEdge(dc.clk)
    dc.drive_req(valid=1, addr=0x40)             # a load miss -> enters fill
    while not dc.req_ready:
        await Timer(1, "ns")
        if not dc.req_ready:
            await FallingEdge(dc.clk)
    await RisingEdge(dc.clk)                      # accept -> fill begins
    await FallingEdge(dc.clk)
    dc.drive_req(valid=0)
    dc.set_abort(1)                              # abort during the fill
    resp_cycles = 0
    for _ in range(200):
        await Timer(1, "ns")
        if dc.rsp_valid:
            break
        assert dc.d_abort == 0, "abort must be gated off during a fill"
        await FallingEdge(dc.clk)
        resp_cycles += 1
    else:
        raise AssertionError("fill never completed")
    assert resp_cycles > 0
    # Fill done, DUT idle with abort still high -> d_abort now propagates.
    await FallingEdge(dc.clk)
    await Timer(1, "ns")
    assert dc.d_abort == 1, "abort should propagate once the fill is done"
    dc.set_abort(0)
    await finish(dut)


@cocotb.test()
async def test_abort_passes_during_store(dut):
    """Scenario 12c (wt_): a store post is an ordinary single (non-atomic) access,
    so abort is allowed to pass to d_abort during it (unlike a fill)."""
    dc = await setup(dut, "wt_", accept_lat=2)   # linger in S_STORE before accept
    await FallingEdge(dc.clk)
    dc.drive_req(valid=1, addr=0x40, we=1, size=SZ_W, wdata=0xFEED_BEEF)  # WT store miss
    while not dc.req_ready:
        await Timer(1, "ns")
        if not dc.req_ready:
            await FallingEdge(dc.clk)
    await RisingEdge(dc.clk)                      # accept -> S_STORE (posting)
    await FallingEdge(dc.clk)
    dc.drive_req(valid=0)
    # Wait until the store is being posted downstream, then assert abort.
    for _ in range(50):
        await Timer(1, "ns")
        if dc.d_req_valid and dc.d_req_we:
            break
        await FallingEdge(dc.clk)
    else:
        raise AssertionError("store post never appeared")
    dc.set_abort(1)
    await Timer(1, "ns")
    assert dc.d_abort == 1, "abort must pass through during a store post"
    dc.set_abort(0)
    # Let the store drain to completion.
    for _ in range(50):
        await Timer(1, "ns")
        if dc.rsp_valid:
            break
        await FallingEdge(dc.clk)
    else:
        raise AssertionError("store never completed")
    await finish(dut)


@cocotb.test()
async def test_bypass(dut):
    """Scenario 13 (bp_): DCACHE_SIZE=0 passes loads and stores straight through —
    every access reaches the downstream slave (no caching), d_req_atomic stays 0,
    and d_abort mirrors abort."""
    dc = await setup(dut, "bp_")
    # Loads: even a reload issues a downstream request; the actual size passes
    # through (a bypass load is not promoted to a word fill), sub-word extract too.
    for a, sz in ((0x40, SZ_W), (0x40, SZ_W), (0x44, SZ_W), (0x41, SZ_B), (0x42, SZ_H)):
        _, dreqs = await dc.load(a, sz)
        assert dreqs == [(a & MASK32, 0, sz, 0, 0)], f"bypass LD 0x{a:08x}: {dreqs}"
        assert dc.rsp_rdata == extract(dc.mem.read(a), a & 3, sz)
    # Stores: pass through, reach memory, never allocate.
    dreqs = await dc.store(0x50, SZ_B, 0x99)
    assert dreqs == [store_req(0x50, SZ_B, 0x99)], f"bypass ST: {dreqs}"
    assert dc.mem.read(0x50) & 0xFF == 0x99
    _, dreqs = await dc.load(0x50, SZ_B)         # still a downstream request
    assert dreqs == [(0x50, 0, SZ_B, 0, 0)]
    await FallingEdge(dc.clk)
    dc.set_abort(1)
    await Timer(1, "ns")
    assert dc.d_abort == 1
    dc.set_abort(0)
    await finish(dut)


@cocotb.test()
async def test_fuzz(dut):
    """Scenario 14: randomized load/store streams (mixed sizes) with jittered
    downstream latency, cross-checked (data + hit/miss + downstream pattern +
    memory) against the model on every access, across all cache geometries."""
    random.seed(2026)
    words = [x * 4 for x in range(0, 16)]        # spans sets/tags; forces conflicts
    for pfx in ("wt_", "wa_", "l8_"):
        dc = await setup(dut, pfx, jitter=True)
        for _ in range(200):
            wa = random.choice(words)
            size = random.choice((SZ_B, SZ_H, SZ_W))
            off = random.choice({SZ_B: (0, 1, 2, 3), SZ_H: (0, 2), SZ_W: (0,)}[size])
            addr = wa + off
            if random.random() < 0.5:
                await check_load(dc, addr, size)
            else:
                await check_store(dc, addr, size, random.getrandbits(32))
    await finish(dut)


@cocotb.test()
async def test_store_rsp_valid_timing(dut):
    """Scenario 17: a store's upstream `rsp_valid` must pulse only when the
    writethrough actually completes downstream (`d_rsp_valid`), never merely when
    S_STORE_RSP is entered — §5.1 "one-cycle pulse; write complete". A slow
    downstream (large rsp_lat) makes S_STORE_RSP span many cycles; if `rsp_valid`
    were held across that state the LSQ would drain (and `halted` assert) while
    the SPI write is still in flight (the §2.2 violation caught in soc_top). Uses
    wt_ so a store *miss* posts a single writethrough with no fill to muddy the
    downstream trace."""
    RSP_LAT = 6
    dc = await setup(dut, "wt_", rsp_lat=RSP_LAT)
    err = None
    try:
        # Issue a cold store (miss -> writethrough, no allocate/fill under
        # WRITETHROUGH). Drive the upstream by hand so the autonomous dslave still
        # supplies realistic downstream timing.
        await FallingEdge(dc.clk)
        dc.drive_req(valid=1, addr=0x40, we=1, size=SZ_W, wdata=0xDEAD_BEEF)
        for _ in range(50):
            await Timer(1, "ns")
            if dc.req_ready:
                break
            await FallingEdge(dc.clk)
        else:
            raise AssertionError("store never accepted")
        await RisingEdge(dc.clk)                 # accept
        await FallingEdge(dc.clk)
        dc.drive_req(valid=0)

        # Watch S_STORE_RSP: rsp_valid must stay low every cycle the writethrough
        # is still outstanding, then rise on the completion cycle (d_rsp_valid).
        rsp_before_complete = 0
        completed = False
        for _ in range(60):
            await FallingEdge(dc.clk)
            await Timer(1, "ns")
            drv = V(dc.s("d_rsp_valid"))
            rv = dc.rsp_valid
            if drv:                              # writethrough completes this cycle
                assert rv == 1, "rsp_valid not asserted on writethrough completion"
                completed = True
                break
            if rv:
                rsp_before_complete += 1
        assert completed, "writethrough never completed"
        assert rsp_before_complete == 0, (
            f"rsp_valid asserted {rsp_before_complete} cycle(s) before the "
            "writethrough completed — store reported done before the SPI write "
            "finished (§2.2 drain would fire early)")

        # One-cycle pulse: rsp_valid drops after the completion cycle.
        await RisingEdge(dc.clk)
        await FallingEdge(dc.clk)
        await Timer(1, "ns")
        assert dc.rsp_valid == 0, "rsp_valid held past completion (not a 1-cycle pulse)"
        assert dc.mem.read(0x40) == 0xDEAD_BEEF, "writethrough did not reach memory"
    except AssertionError as e:
        err = e
    await finish(dut)
    if err:
        raise err
