# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/cache/icache.v — the read-only optional instruction cache
# (docs/architecture.md §5.4), with its cache_mem.v storage submodule.
#
# test_modules/icache_tb.v instantiates four DUTs, reachable by signal prefix:
#   dm_ (32B/1-way/4B), l4_ (32B/2-way/4B), l8_ (64B/2-way/8B), bp_ (bypass).
# This module plays *both* neighbours of the DUT (docs/verification/icache.md):
#
#   - Upstream master — drives req_*/abort like the prefetch unit, single
#     outstanding: assert a request, wait for req_ready, then for the rsp_valid
#     pulse; capture rsp_rdata.
#   - Downstream §5.1 slave (dslave) — autonomous, models the SPI memory behind
#     the arbiter: grants i_req_ready, returns i_rsp_rdata = mem(addr) after a
#     latency, and logs every accepted (i_req_addr, i_req_atomic).
#
# A Python RefCache mirrors each DUT's geometry (sets/ways/valid/LRU + victim
# policy) to predict hit/miss, the returned word, and the downstream-request
# pattern. mem(addr) is a recognizable function of the address.
#
# Repo cocotb rules: the clock is restarted per test in setup(); the autonomous
# dslave is retired in setup()/finish() so no start_soon writer is live in the
# return delta; every test ends with an unconditional trailing await (finish()).
#
# See docs/verification/icache.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

MASK32 = 0xFFFF_FFFF

# prefix -> (ICACHE_SIZE, CACHE_WAYS, CACHE_BLOCK); block 0 marks the bypass DUT.
GEO = {
    "dm_": (32, 1, 4),
    "l4_": (32, 2, 4),
    "l8_": (64, 2, 8),
    "bp_": (0, 0, 0),
}


def default_word(addr):
    """Backing-memory word at a word address — distinct from the address itself."""
    return ((addr & ~3) ^ 0xC0DE_0000) & MASK32


def V(sig):
    return int(sig.value)


# ---------------------------------------------------------------------------
# Mem: mutable word-addressed backing store behind the downstream slave.
# ---------------------------------------------------------------------------
class Mem:
    def __init__(self):
        self.ov = {}

    def read(self, addr):
        a = addr & ~3
        return self.ov.get(a, default_word(a))

    def write(self, addr, val):
        self.ov[addr & ~3] = val & MASK32


# ---------------------------------------------------------------------------
# RefCache: golden model of the DUT's geometry and replacement policy.
# ---------------------------------------------------------------------------
def _log2(n):
    return n.bit_length() - 1


class RefCache:
    def __init__(self, size, ways, block):
        self.ways = ways
        self.block = block
        self.sets = size // (ways * block)
        self.wpl = block // 4
        self.offw = _log2(block)
        self.idxw = _log2(self.sets)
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

    def access(self, addr, mem):
        """Return (hit, data, dreqs) where dreqs is the expected list of
        (downstream addr, i_req_atomic) issued for this access."""
        s, t = self.index(addr), self.tag(addr)
        for w in range(self.ways):
            if self.tags[s][w] == t:
                self._touch(s, w)
                return True, self.data[s][w][self.word_sel(addr)], []
        # miss: first invalid way, else the LRU way
        victim = next((w for w in range(self.ways) if self.tags[s][w] is None),
                      self.lru[s])
        base = self.line_base(addr)
        line, dreqs = [], []
        for b in range(self.wpl):
            wa = base + 4 * b
            line.append(mem.read(wa))
            dreqs.append((wa, 1 if b != self.wpl - 1 else 0))
        self.tags[s][victim] = t
        self.data[s][victim] = line
        self._touch(s, victim)
        return False, line[self.word_sel(addr)], dreqs


# ---------------------------------------------------------------------------
# IC: binding to one DUT's prefixed signals + its models (mem, log, ref).
# ---------------------------------------------------------------------------
class IC:
    def __init__(self, dut, pfx):
        self.dut = dut
        self.clk = dut.clk
        self.pfx = pfx
        self.size, self.ways, self.block = GEO[pfx]
        self.bypass = (self.size == 0)
        self.mem = Mem()
        self.log = []
        self.ref = None if self.bypass else RefCache(self.size, self.ways, self.block)

    def s(self, name):
        return getattr(self.dut, self.pfx + name)

    # --- upstream master drive ---
    def drive_req(self, valid=0, addr=0):
        self.s("req_valid").value = valid
        self.s("req_addr").value = addr & MASK32
        self.s("req_we").value = 0
        self.s("req_size").value = 2
        self.s("req_wdata").value = 0

    def set_abort(self, v):
        self.s("abort").value = v

    # --- downstream slave drive ---
    def drive_dbus(self, req_ready=0, rsp_valid=0, rsp_data=0):
        self.s("i_req_ready").value = req_ready
        self.s("i_rsp_valid").value = rsp_valid
        self.s("i_rsp_rdata").value = rsp_data & MASK32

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
    def i_req_valid(self):
        return V(self.s("i_req_valid"))

    @property
    def i_req_addr(self):
        return V(self.s("i_req_addr"))

    @property
    def i_req_atomic(self):
        return V(self.s("i_req_atomic"))

    @property
    def i_abort(self):
        return V(self.s("i_abort"))

    # --- one upstream fetch (single outstanding); returns (data, dreqs) ---
    async def fetch(self, addr, resp_timeout=2000):
        before = len(self.log)
        await FallingEdge(self.clk)
        self.drive_req(valid=1, addr=addr)
        # Hold the request until req_ready is seen; accept fires the next rising.
        for _ in range(resp_timeout):
            await Timer(1, "ns")
            if self.req_ready:
                break
            await FallingEdge(self.clk)
        else:
            raise AssertionError(f"{self.pfx}fetch 0x{addr:08x}: never accepted")
        await RisingEdge(self.clk)              # accept
        await FallingEdge(self.clk)
        self.drive_req(valid=0)
        # Wait for the one-cycle upstream response pulse.
        for _ in range(resp_timeout):
            await Timer(1, "ns")
            if self.rsp_valid:
                return self.rsp_rdata, self.log[before:]
            await FallingEdge(self.clk)
        raise AssertionError(f"{self.pfx}fetch 0x{addr:08x}: no response")


# ---------------------------------------------------------------------------
# dslave: autonomous downstream §5.1 slave. Samples the DUT's request outputs at
# the falling edge (registered/settled) and drives its response inputs there too,
# so accept/response land cleanly on the following rising edge. Logs each accept.
# ---------------------------------------------------------------------------
async def dslave(ic, accept_lat=0, rsp_lat=2, jitter=False):
    ic.drive_dbus(0, 0, 0)
    cnt = 0            # response countdown (0 = idle)
    pend = 0
    acc_wait = accept_lat
    while True:
        await FallingEdge(ic.clk)
        req_ready = rsp_valid = 0
        rsp_data = 0
        if cnt > 0:
            cnt -= 1
            if cnt == 0:
                rsp_valid = 1
                rsp_data = ic.mem.read(pend)
        elif ic.i_req_valid:
            if acc_wait > 0:
                acc_wait -= 1
            else:
                req_ready = 1
                pend = ic.i_req_addr
                ic.log.append((pend, ic.i_req_atomic))
                cnt = random.randint(1, 3) if jitter else rsp_lat
                acc_wait = random.randint(0, 2) if jitter else accept_lat
        else:
            acc_wait = accept_lat
        ic.drive_dbus(req_ready, rsp_valid, rsp_data)


# ---------------------------------------------------------------------------
# Per-test lifecycle. One autonomous dslave alive at a time (teardown safety).
# ---------------------------------------------------------------------------
_slave = None


async def setup(dut, pfx, accept_lat=0, rsp_lat=2, jitter=False):
    """Restart the clock, idle every DUT, reset, and start the dslave bound to
    the targeted DUT. Returns a fresh IC (fresh mem/log/ref)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in GEO:
        IC(dut, p).idle()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)
    ic = IC(dut, pfx)
    _slave = cocotb.start_soon(dslave(ic, accept_lat, rsp_lat, jitter))
    await ClockCycles(dut.clk, 1)
    return ic


async def finish(dut):
    """Unconditional end-of-test await; retire the slave first (FST teardown)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    await ClockCycles(dut.clk, 2)


async def do_reset(ic):
    """Pulse rst_n (shared across DUTs) and reset the reference model."""
    await FallingEdge(ic.clk)
    ic.dut.rst_n.value = 0
    await ClockCycles(ic.clk, 3)
    ic.dut.rst_n.value = 1
    await ClockCycles(ic.clk, 2)
    ic.ref.reset()


async def check(ic, addr, expect_hit=None):
    """Fetch addr and cross-check data + downstream-request pattern against the
    reference model. Optionally assert the intended hit/miss."""
    exp_hit, exp_data, exp_dreqs = ic.ref.access(addr, ic.mem)
    data, dreqs = await ic.fetch(addr)
    assert data == exp_data, (
        f"{ic.pfx}0x{addr:08x}: data 0x{data:08x} != expected 0x{exp_data:08x}")
    assert dreqs == exp_dreqs, (
        f"{ic.pfx}0x{addr:08x}: downstream {dreqs} != expected {exp_dreqs}")
    if expect_hit is not None:
        assert exp_hit == expect_hit, (
            f"{ic.pfx}0x{addr:08x}: model says hit={exp_hit}, test expected {expect_hit}")
    return exp_hit


# ===========================================================================
# Directed tests
# ===========================================================================

@cocotb.test()
async def test_cold_miss_then_hit(dut):
    """Scenario 1: a cold fetch misses (issues the fill), a refetch hits with no
    downstream traffic."""
    for pfx in ("dm_", "l4_", "l8_"):
        ic = await setup(dut, pfx)
        await check(ic, 0x40, expect_hit=False)
        await check(ic, 0x40, expect_hit=True)
    await finish(dut)


@cocotb.test()
async def test_line_fill_word_select(dut):
    """Scenario 2 (l8_, 2 words/line): the base-word miss fills the whole line;
    the sibling word then hits and returns its own data."""
    ic = await setup(dut, "l8_")
    await check(ic, 0x40, expect_hit=False)      # fills words 0x40 and 0x44
    await check(ic, 0x44, expect_hit=True)       # sibling word: hit
    await finish(dut)


@cocotb.test()
async def test_atomic_fill_beats(dut):
    """Scenario 3: a 2-word (l8_) fill issues beats to base then base+4 with
    i_req_atomic = 1,0; a single-word (dm_) fill carries a lone atomic=0 beat."""
    ic = await setup(dut, "l8_")
    _, dreqs = await ic.fetch(0x40)
    assert dreqs == [(0x40, 1), (0x44, 0)], f"l8_ fill beats {dreqs}"

    ic = await setup(dut, "dm_")
    _, dreqs = await ic.fetch(0x40)
    assert dreqs == [(0x40, 0)], f"dm_ fill beats {dreqs}"
    await finish(dut)


@cocotb.test()
async def test_dm_conflict(dut):
    """Scenario 4 (dm_): B evicts A in the same set; refetching A misses again."""
    ic = await setup(dut, "dm_")
    A, B = 0x00, 0x20                            # same set 0, different tags
    assert ic.ref.index(A) == ic.ref.index(B) and ic.ref.tag(A) != ic.ref.tag(B)
    await check(ic, A, expect_hit=False)
    await check(ic, B, expect_hit=False)         # evicts A
    await check(ic, A, expect_hit=False)         # A gone: miss again
    await finish(dut)


@cocotb.test()
async def test_lru_eviction(dut):
    """Scenario 5 (l4_, 2-way): fill both ways with A,B; touch A so B is LRU; C
    evicts B (not A). Afterward A hits and B misses."""
    ic = await setup(dut, "l4_")
    A, B, C = 0x00, 0x10, 0x20                   # same set 0, three distinct tags
    idx = ic.ref.index
    assert idx(A) == idx(B) == idx(C)
    await check(ic, A, expect_hit=False)         # way0
    await check(ic, B, expect_hit=False)         # way1 (invalid-first)
    await check(ic, A, expect_hit=True)          # A recent -> B is LRU
    await check(ic, C, expect_hit=False)         # evicts B (LRU way)
    await check(ic, A, expect_hit=True)          # A still resident
    await check(ic, B, expect_hit=False)         # B was evicted
    await finish(dut)


@cocotb.test()
async def test_staleness_then_reset(dut):
    """Scenario 6 (dm_): the read-only I$ never observes a backing-store change —
    a refetch of a cached line returns the stale word. Reset reloads it cold."""
    ic = await setup(dut, "dm_")
    A = 0x40
    d0, _ = await ic.fetch(A)
    assert d0 == default_word(A)
    ic.ref.access(A, ic.mem)                     # keep the model in step with the DUT

    ic.mem.write(A, 0xDEAD_BEEF)                 # mutate memory behind the cache
    hit = await check(ic, A, expect_hit=True)    # still cached: stale value, no dreq
    assert hit
    d1, dreqs1 = await ic.fetch(A)
    assert d1 == d0 and d1 != 0xDEAD_BEEF and dreqs1 == [], "I$ should be stale"
    ic.ref.access(A, ic.mem)

    await do_reset(ic)                           # reset clears the cache
    await check(ic, A, expect_hit=False)         # cold reload sees the new value
    d2, _ = await ic.fetch(A)
    assert d2 == 0xDEAD_BEEF, f"post-reset reload 0x{d2:08x} != 0xDEADBEEF"
    await finish(dut)


@cocotb.test()
async def test_reset_clears(dut):
    """Scenario 7 (l4_): after caching several lines, a reset makes every
    subsequent fetch miss (valid mass-clear)."""
    ic = await setup(dut, "l4_")
    addrs = [0x00, 0x04, 0x10, 0x14]
    for a in addrs:
        await check(ic, a)
    for a in addrs:                              # now resident: hits
        await check(ic, a, expect_hit=True)
    await do_reset(ic)
    for a in addrs:                              # cold again: all miss
        await check(ic, a, expect_hit=False)
    await finish(dut)


@cocotb.test()
async def test_abort_idle_propagates(dut):
    """Scenario 8a (l8_): while idle, i_abort mirrors the upstream abort (it tears
    down a held/idle downstream burst)."""
    ic = await setup(dut, "l8_")
    await check(ic, 0x40)                         # leave a line cached, DUT idle
    await FallingEdge(ic.clk)
    ic.set_abort(1)
    await Timer(1, "ns")
    assert ic.i_abort == 1, "idle abort should propagate to i_abort"
    ic.set_abort(0)
    await Timer(1, "ns")
    assert ic.i_abort == 0
    await finish(dut)


@cocotb.test()
async def test_abort_gated_during_fill(dut):
    """Scenario 8b (l8_): abort asserted mid-fill must NOT reach i_abort (it would
    break the atomic burst); the fill still completes with exactly one rsp."""
    ic = await setup(dut, "l8_", rsp_lat=2)
    await FallingEdge(ic.clk)
    ic.drive_req(valid=1, addr=0x40)             # a miss -> enters fill
    while not ic.req_ready:
        await Timer(1, "ns")
        if not ic.req_ready:
            await FallingEdge(ic.clk)
    await RisingEdge(ic.clk)                      # accept -> fill begins
    await FallingEdge(ic.clk)
    ic.drive_req(valid=0)
    ic.set_abort(1)                              # abort during the fill
    resp_cycles = 0
    for _ in range(200):
        await Timer(1, "ns")
        if ic.rsp_valid:
            break
        assert ic.i_abort == 0, "abort must be gated off during a fill"
        await FallingEdge(ic.clk)
        resp_cycles += 1
    else:
        raise AssertionError("fill never completed")
    assert resp_cycles > 0
    # Fill done, DUT idle with abort still high -> i_abort now propagates.
    await FallingEdge(ic.clk)
    await Timer(1, "ns")
    assert ic.i_abort == 1, "abort should propagate once the fill is done"
    ic.set_abort(0)
    await finish(dut)


@cocotb.test()
async def test_bypass(dut):
    """Scenario 9 (bp_): ICACHE_SIZE=0 passes requests straight through — every
    fetch reaches the downstream slave (no caching), i_req_atomic stays 0, and
    i_abort mirrors abort."""
    ic = await setup(dut, "bp_")
    for a in (0x40, 0x40, 0x44):                 # even a refetch issues a dreq
        _, dreqs = await ic.fetch(a)
        assert dreqs == [(a, 0)], f"bypass 0x{a:08x}: {dreqs}"
        assert ic.rsp_rdata == ic.mem.read(a)
    await FallingEdge(ic.clk)
    ic.set_abort(1)
    await Timer(1, "ns")
    assert ic.i_abort == 1
    ic.set_abort(0)
    await finish(dut)


@cocotb.test()
async def test_fuzz(dut):
    """Scenario 10: randomized fetch streams with jittered downstream latency,
    cross-checked (data + hit/miss + downstream pattern) against the model on
    every fetch, across all cache geometries."""
    random.seed(12345)
    addrs = [x * 4 for x in range(0, 32)]        # spans sets/tags; forces conflicts
    for pfx in ("dm_", "l4_", "l8_"):
        ic = await setup(dut, pfx, jitter=True)
        for _ in range(160):
            await check(ic, random.choice(addrs))
    await finish(dut)
