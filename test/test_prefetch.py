# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/core/prefetch.v — the sequential prefetch unit
# (fetch PC + FIFO + burst sequencing, docs/architecture.md §4.4).
#
# test_modules/prefetch_tb.v instantiates four DUTs, one per PREFETCH_DEPTH
# {0,2,4,8}, each reachable by its signal prefix (p0_/p2_/p4_/p8_). This module
# plays *both* neighbours of the DUT:
#
#   - Core side  — drives instr_ready / redirect_* / halt, observes instr_*.
#   - Bus  side  — a single-outstanding §5.1 slave (bus_slave) that accepts a
#                  request and, after a latency, returns rsp_rdata = mem(addr).
#                  For the two timing-critical redirect tests the bus is instead
#                  driven by hand, cycle by cycle, for exact control.
#
# The scoreboard is black-box: the k-th word the core pops since the most recent
# redirect (or reset) must have instr_pc == base + 4k and instr == mem(pc). A
# light white-box peek at the DUT's `count` is used only for occupancy / FIFO-full
# assertions.
#
# Repo cocotb rules: the clock is restarted per-test in setup(); every test ends
# with an unconditional trailing await.
#
# See docs/verification/prefetch.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

RESET_PC = 0x0000_0000
MASK32 = 0xFFFF_FFFF

DEPTHS = {"p0_": 1, "p2_": 2, "p4_": 4, "p8_": 8}  # prefix -> CAP


def mem(pc):
    """Instruction word stored at `pc` — a recognizable function of the PC, so a
    fetched word both proves its address and is distinct from it."""
    return (pc ^ 0xC0DE_0000) & MASK32


def V(sig):
    return int(sig.value)


# ---------------------------------------------------------------------------
# PF: thin binding to one DUT's prefixed signals.
# ---------------------------------------------------------------------------
class PF:
    def __init__(self, dut, pfx):
        self.dut = dut
        self.clk = dut.clk
        self.pfx = pfx
        self.cap = DEPTHS[pfx]

    def s(self, name):
        return getattr(self.dut, self.pfx + name)

    # --- core-side drive ---
    def drive_core(self, ready=0, redirect_valid=0, redirect_pc=0, halt=0):
        self.s("instr_ready").value = ready
        self.s("redirect_valid").value = redirect_valid
        self.s("redirect_pc").value = redirect_pc & MASK32
        self.s("halt").value = halt

    # --- bus-side drive ---
    def drive_bus(self, req_ready=0, rsp_valid=0, rsp_rdata=0):
        self.s("req_ready").value = req_ready
        self.s("rsp_valid").value = rsp_valid
        self.s("rsp_rdata").value = rsp_rdata & MASK32

    def idle(self):
        self.drive_core()
        self.drive_bus()

    # --- observations ---
    @property
    def instr_valid(self):
        return V(self.s("instr_valid"))

    @property
    def instr(self):
        return V(self.s("instr"))

    @property
    def instr_pc(self):
        return V(self.s("instr_pc"))

    @property
    def req_valid(self):
        return V(self.s("req_valid"))

    @property
    def req_addr(self):
        return V(self.s("req_addr"))

    @property
    def req_size(self):
        return V(self.s("req_size"))

    @property
    def req_we(self):
        return V(self.s("req_we"))

    @property
    def abort(self):
        return V(self.s("abort"))

    @property
    def count(self):
        # white-box peek, used only for occupancy / full assertions
        return V(getattr(self.dut, "dut_d%d" % (0 if self.pfx == "p0_" else self.cap)).count)


# ---------------------------------------------------------------------------
# Scoreboard: black-box in-order stream check.
# ---------------------------------------------------------------------------
class Scoreboard:
    def __init__(self, base=RESET_PC):
        self.expected = base & MASK32
        self.pops = 0

    def redirect(self, pc):
        self.expected = pc & MASK32

    def observe_pop(self, pc, word):
        assert pc == self.expected, (
            f"pop #{self.pops}: instr_pc=0x{pc:08x} expected 0x{self.expected:08x}"
        )
        assert word == mem(pc), (
            f"pop @0x{pc:08x}: instr=0x{word:08x} expected 0x{mem(pc):08x}"
        )
        self.expected = (self.expected + 4) & MASK32
        self.pops += 1


# ---------------------------------------------------------------------------
# bus_slave: registered single-outstanding §5.1 slave (autonomous). Mirrors the
# proven pattern in test_bus_arbiter.py: reads the request at the rising edge,
# holds req_ready low on the response cycle so accept and response never coincide.
# The prefetch never writes, so req_we/size/wdata are ignored.
# ---------------------------------------------------------------------------
async def bus_slave(pf, rsp_latency=2, accept_latency=0):
    pf.s("req_ready").value = int(accept_latency == 0)
    pf.s("rsp_valid").value = 0
    pf.s("rsp_rdata").value = 0
    cnt = 0
    pend = 0
    wait = accept_latency
    while True:
        await RisingEdge(pf.clk)
        rvld = pf.req_valid
        raddr = pf.req_addr
        rrdy = V(pf.s("req_ready"))
        rsp_v = 0
        rsp_d = 0
        if cnt > 0:
            cnt -= 1
            if cnt == 0:                      # response due this coming cycle
                rsp_v = 1
                rsp_d = mem(pend)
                pf.s("req_ready").value = 0
                wait = accept_latency
        else:
            if rrdy and rvld:                 # accept
                pend = raddr
                cnt = rsp_latency
                pf.s("req_ready").value = 0
                wait = accept_latency
            elif rvld and wait > 0:           # backpressure
                wait -= 1
                pf.s("req_ready").value = 0
            elif rvld:                        # waited long enough: accept next
                pf.s("req_ready").value = 1
            else:                             # idle
                pf.s("req_ready").value = int(accept_latency == 0)
                wait = accept_latency
        pf.s("rsp_valid").value = rsp_v
        pf.s("rsp_rdata").value = rsp_d


# ---------------------------------------------------------------------------
# core_step: advance one cycle, driving core stimulus for the coming rising edge
# and (after settling) recording whether that edge pops the head. Core inputs are
# driven at the falling edge; the autonomous bus_slave acts on rising edges, so
# the two never contend for a signal.
# ---------------------------------------------------------------------------
async def core_step(pf, sb=None, ready=0, redirect=None, halt=0):
    await FallingEdge(pf.clk)
    rv = 1 if redirect is not None else 0
    rpc = redirect if redirect is not None else 0
    pf.drive_core(ready=ready, redirect_valid=rv, redirect_pc=rpc, halt=halt)
    await Timer(1, "ns")                      # let combinational outputs settle
    iv = pf.instr_valid
    ipc = pf.instr_pc if iv else None
    iw = pf.instr if iv else None
    if sb is not None:
        if redirect is not None:
            sb.redirect(redirect)             # flush; RTL suppresses the pop
        elif ready and iv:
            sb.observe_pop(ipc, iw)           # this head pops at the coming edge
    return iv


async def fill_to_cap(pf):
    """Drive the bus by hand until the FIFO is full (count == CAP), leaving no
    request outstanding and the bus idle. Words are the sequential mem(addr)."""
    for _ in range(pf.cap * 40 + 40):
        await FallingEdge(pf.clk)
        if pf.count == pf.cap:
            pf.drive_bus(req_ready=0)
            return
        if pf.req_valid:
            addr = pf.req_addr
            pf.drive_bus(req_ready=1)                 # accept
            await RisingEdge(pf.clk)
            await FallingEdge(pf.clk)
            pf.drive_bus(req_ready=0, rsp_valid=1, rsp_rdata=mem(addr))
            await RisingEdge(pf.clk)                  # response -> word buffered
            await FallingEdge(pf.clk)
            pf.drive_bus(rsp_valid=0)
    raise AssertionError(f"{pf.pfx} never filled to CAP {pf.cap}")


# Handle to the one autonomous bus_slave currently alive. Kept at module scope so
# that multi-depth tests (which call setup() once per depth) never leave several
# slaves driving the bus into the return delta — a lingering start_soon writer at
# teardown corrupts this build's FST dump close (segfault after "passed"). setup()
# retires the previous slave before starting a new one; finish() retires the last.
_slave = None


async def setup(dut, pfx="p2_", slave=True, rsp_latency=2, accept_latency=0):
    """Restart the clock, idle every DUT, reset, and (optionally) start the
    autonomous bus slave on the targeted DUT. Returns the PF binding."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in DEPTHS:
        PF(dut, p).idle()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)
    pf = PF(dut, pfx)
    if slave:
        _slave = cocotb.start_soon(bus_slave(pf, rsp_latency, accept_latency))
    await ClockCycles(dut.clk, 1)
    return pf


async def finish(dut):
    """Unconditional end-of-test await. Retires the autonomous slave first so no
    start_soon writer is active in the return delta (FST teardown safety), then
    lets the clock run a couple more cycles."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    await ClockCycles(dut.clk, 2)


# ===========================================================================
# Directed tests
# ===========================================================================

@cocotb.test()
async def test_sequential_fill_and_drain(dut):
    """Scenarios 1 & 3: fill the FIFO from RESET_PC, then drain it. The popped
    stream must match mem(pc) in strict PC order, and occupancy never exceeds
    CAP."""
    for pfx in DEPTHS:
        pf = await setup(dut, pfx, rsp_latency=2)
        sb = Scoreboard()
        # Let it fill without popping, then drain by popping every cycle.
        for _ in range(40):
            await core_step(pf, sb, ready=0)
            assert pf.count <= pf.cap, f"{pfx} occupancy {pf.count} > CAP {pf.cap}"
        for _ in range(120):
            await core_step(pf, sb, ready=1)
            assert pf.count <= pf.cap, f"{pfx} occupancy {pf.count} > CAP {pf.cap}"
        assert sb.pops > 20, f"{pfx} drained too few words ({sb.pops})"
    await finish(dut)


@cocotb.test()
async def test_full_holds_no_abort(dut):
    """Scenario 2: with the core never popping, req_valid must deassert once the
    FIFO is full, and abort must stay low (the burst is held, not torn down)."""
    for pfx in DEPTHS:
        pf = await setup(dut, pfx, rsp_latency=1)
        for _ in range(60):
            await core_step(pf, ready=0)
        assert pf.count == pf.cap, f"{pfx} never reached full ({pf.count}/{pf.cap})"
        assert pf.req_valid == 0, f"{pfx} still requesting while full"
        assert pf.abort == 0, f"{pfx} asserted abort while merely full"
    await finish(dut)


@cocotb.test()
async def test_req_attributes(dut):
    """Instruction port is read-only, word-sized (req_we=0, req_size=2)."""
    pf = await setup(dut, "p4_", slave=False)
    pf.drive_bus(req_ready=0)
    await core_step(pf, ready=0)
    assert pf.req_valid == 1, "should be requesting after reset"
    assert pf.req_we == 0, "instruction fetch must not write"
    assert pf.req_size == 2, "instruction fetch must be word-sized"
    assert pf.req_addr == RESET_PC, "first fetch must be RESET_PC"
    await finish(dut)


@cocotb.test()
async def test_redirect_no_outstanding(dut):
    """Scenario 4: redirect while nothing is in flight. The FIFO flushes, the
    stream resumes at redirect_pc, and abort asserts from the redirect until the
    fresh stream's first accept, then clears. Bus is driven by hand so the
    (transient) abort window is observed deterministically rather than racing an
    autonomous slave."""
    for pfx in DEPTHS:
        pf = await setup(dut, pfx, slave=False)
        pf.drive_bus(req_ready=0)
        sb = Scoreboard()
        # Fill to capacity -> no request outstanding, bus idle.
        await fill_to_cap(pf)

        # Redirect with the bus idle: nothing in flight to discard.
        target = 0x0000_2000
        await FallingEdge(pf.clk)
        pf.drive_core(redirect_valid=1, redirect_pc=target)
        sb.redirect(target)
        await RisingEdge(pf.clk)                       # latch redirect (flush)
        await FallingEdge(pf.clk)
        pf.drive_core()                                # drop redirect
        await Timer(1, "ns")
        assert pf.instr_valid == 0, f"{pfx} FIFO not flushed on redirect"
        assert pf.abort == 1, f"{pfx} abort not held after redirect (bus idle)"
        assert pf.req_valid == 1 and pf.req_addr == target, (
            f"{pfx} did not re-request from target 0x{target:08x}"
        )

        # Accept the first new request; abort must clear.
        pf.drive_bus(req_ready=1)
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_bus(req_ready=0)
        await Timer(1, "ns")
        assert pf.abort == 0, f"{pfx} abort stuck high after re-issue accept"

        # Respond and pop: the stream must resume exactly at target.
        pf.drive_bus(rsp_valid=1, rsp_rdata=mem(target))
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_bus(rsp_valid=0)
        await Timer(1, "ns")
        assert pf.instr_valid == 1, f"{pfx} no word after redirect"
        sb.observe_pop(pf.instr_pc, pf.instr)
        pf.drive_core(ready=1)
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_core()
    await finish(dut)


@cocotb.test()
async def test_redirect_discards_stale_word(dut):
    """Scenario 5 (headline §4.4): a redirect arrives with a fetch in flight. The
    in-flight word must be discarded — never popped — and the stream resumes at
    redirect_pc. Bus is driven by hand for exact timing."""
    for pfx in ("p2_", "p4_", "p0_"):
        pf = await setup(dut, pfx, slave=False)
        pf.drive_bus(req_ready=0)
        sb = Scoreboard()

        # Accept exactly one request (the fetch at RESET_PC), then hold the
        # response so it stays in flight.
        await FallingEdge(pf.clk)
        stale_addr = pf.req_addr
        assert pf.req_valid == 1
        pf.drive_bus(req_ready=1)              # accept at the coming edge
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_bus(req_ready=0)              # request now outstanding, no rsp yet

        # Redirect while that word is still in flight.
        target = 0x0000_4400
        pf.drive_core(redirect_valid=1, redirect_pc=target)
        sb.redirect(target)
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_core()                        # drop redirect
        assert pf.abort == 1, f"{pfx} abort not held through stale-wait"

        # Now deliver the STALE response. It must be swallowed (not enter FIFO).
        pf.drive_bus(rsp_valid=1, rsp_rdata=mem(stale_addr))
        await RisingEdge(pf.clk)
        await FallingEdge(pf.clk)
        pf.drive_bus(rsp_valid=0)
        assert pf.instr_valid == 0, f"{pfx} stale word leaked into the FIFO"

        # Serve the redirected stream by hand and check the popped words.
        pc = target
        for _ in range(6):
            # accept the (new) request
            for _ in range(20):
                if pf.req_valid and (pf.req_addr & MASK32) == (pc & MASK32):
                    break
                await FallingEdge(pf.clk)
            assert pf.req_valid == 1, f"{pfx} did not re-request from target"
            assert pf.req_addr == pc, f"{pfx} re-fetch addr 0x{pf.req_addr:08x} != 0x{pc:08x}"
            pf.drive_bus(req_ready=1)
            await RisingEdge(pf.clk)
            await FallingEdge(pf.clk)
            pf.drive_bus(req_ready=0, rsp_valid=1, rsp_rdata=mem(pc))
            await RisingEdge(pf.clk)
            await FallingEdge(pf.clk)
            pf.drive_bus(rsp_valid=0)
            # head should now be the word at pc; pop it
            await Timer(1, "ns")
            assert pf.instr_valid == 1, f"{pfx} no word available at 0x{pc:08x}"
            sb.observe_pop(pf.instr_pc, pf.instr)
            pf.drive_core(ready=1)
            await RisingEdge(pf.clk)
            await FallingEdge(pf.clk)
            pf.drive_core(ready=0)
            pc = (pc + 4) & MASK32
        assert sb.pops == 6, f"{pfx} popped {sb.pops} of the redirected stream"
    await finish(dut)


@cocotb.test()
async def test_redirect_coincident_with_rsp(dut):
    """Scenario 6: the in-flight word's response arrives the *same* cycle as the
    redirect. It must be discarded, not pushed."""
    pf = await setup(dut, "p4_", slave=False)
    pf.drive_bus(req_ready=0)

    # Accept one request, leaving it in flight.
    await FallingEdge(pf.clk)
    assert pf.req_valid == 1
    pf.drive_bus(req_ready=1)
    await RisingEdge(pf.clk)
    await FallingEdge(pf.clk)
    pf.drive_bus(req_ready=0)

    # Same edge: assert redirect AND the stale response together.
    target = 0x0000_5000
    pf.drive_core(redirect_valid=1, redirect_pc=target)
    pf.drive_bus(rsp_valid=1, rsp_rdata=mem(0xDEAD))   # stale payload
    await RisingEdge(pf.clk)
    await FallingEdge(pf.clk)
    pf.drive_core()
    pf.drive_bus(rsp_valid=0)
    await Timer(1, "ns")
    assert pf.instr_valid == 0, "coincident stale response was wrongly pushed"

    # The next request must come from the redirect target.
    for _ in range(10):
        if pf.req_valid:
            break
        await FallingEdge(pf.clk)
    assert pf.req_addr == target, f"post-redirect fetch 0x{pf.req_addr:08x} != target"
    await finish(dut)


@cocotb.test()
async def test_halt(dut):
    """Scenario 7: halt stops issuing and asserts abort; a word already in flight
    completes and IS buffered (halt is not a flush); resume restores the stream."""
    pf = await setup(dut, "p4_", rsp_latency=2)
    sb = Scoreboard()
    # Let a couple of words buffer.
    for _ in range(12):
        await core_step(pf, sb, ready=0)
    n_before = pf.count
    # Assert halt for a while.
    for _ in range(15):
        await core_step(pf, sb, ready=0, halt=1)
        assert pf.abort == 1, "abort must assert while halted"
        assert pf.req_valid == 0, "must not issue new fetches while halted"
    assert pf.count >= n_before, "buffered words were lost during halt"
    # Release halt; the buffered stream must still be correct and refill.
    for _ in range(80):
        await core_step(pf, sb, ready=1)
    assert sb.pops > 4, "no words drained after halt release"
    await finish(dut)


@cocotb.test()
async def test_region_boundary_stop(dut):
    """Scenario 8: sequential fetch stops at the peripheral boundary 0x80000000 —
    the DUT never issues a request with req_addr[31]=1 — but sub-boundary words
    stay consumable. Scenario 9: a data-region redirect (0x40000000) is legal."""
    pf = await setup(dut, "p8_", rsp_latency=1)
    sb = Scoreboard()
    # Redirect to just below the boundary: two legal words at ...F8 and ...FC.
    base = 0x7FFF_FFF8
    await core_step(pf, sb, ready=0, redirect=base)
    for _ in range(60):
        await core_step(pf, sb, ready=0)
        assert (pf.req_addr & 0x8000_0000) == 0 or pf.req_valid == 0, (
            f"issued speculative fetch into peripheral region: 0x{pf.req_addr:08x}"
        )
    # Drain: exactly the two sub-boundary words (base, base+4) must appear, in
    # order (enforced by the scoreboard), and nothing at/above the boundary.
    for _ in range(20):
        await core_step(pf, sb, ready=1)
    assert sb.pops == 2, f"expected 2 sub-boundary words, got {sb.pops}"
    assert sb.expected == ((base + 8) & MASK32), (
        f"stream did not stop at boundary (expected next 0x{sb.expected:08x})"
    )

    # Data-region fetch is legal (addr[31]=0).
    pf2 = await setup(dut, "p8_", rsp_latency=1)
    sb2 = Scoreboard()
    dregion = 0x4000_0000
    await core_step(pf2, sb2, ready=0, redirect=dregion)
    for _ in range(60):
        await core_step(pf2, sb2, ready=1)
    assert sb2.expected > dregion, "data-region fetch did not proceed"
    await finish(dut)


# ===========================================================================
# Randomized stress with the golden-model scoreboard
# ===========================================================================

@cocotb.test()
async def test_random_stream(dut):
    """Per depth: random pops, random word-aligned redirects (kept in low
    addresses so region-stop never trips), random halt pulses, and randomized
    bus latency — all checked live against the scoreboard. Also asserts abort is
    never raised while merely full with no halt/redirect pending."""
    for pfx in DEPTHS:
        rnd = random.Random(0xBEEF ^ hash(pfx))
        pf = await setup(dut, pfx, rsp_latency=rnd.randint(1, 4),
                         accept_latency=rnd.randint(0, 2))
        sb = Scoreboard()
        halt = 0
        for i in range(1500):
            redirect = None
            if rnd.random() < 0.03:
                redirect = (rnd.randint(0, 0x3FFF) * 4) & MASK32
            if rnd.random() < 0.05:
                halt ^= 1
            ready = 1 if rnd.random() < 0.6 else 0
            # Full-with-no-abort invariant. Sample count/abort against the DUT's
            # *currently driven* halt/redirect inputs (abort is combinational in
            # halt), not this iteration's about-to-be-driven values.
            if (pf.count == pf.cap and V(pf.s("halt")) == 0
                    and V(pf.s("redirect_valid")) == 0):
                assert pf.abort == 0, f"{pfx} abort raised while merely full"
            await core_step(pf, sb, ready=ready, redirect=redirect, halt=halt)
        assert sb.pops > 50, f"{pfx} random run popped too few words ({sb.pops})"
    await finish(dut)
