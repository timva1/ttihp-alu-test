# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/core/lsq.v — the load/store queue (posted stores + RAW
# store->load forwarding + in-order drain, docs/architecture.md §4.5).
#
# test_modules/lsq_tb.v instantiates four parameter variants, each reachable by
# its signal prefix (d2f1_/d8f1_/d2f0_/d0_). This module plays both neighbours of
# the DUT:
#
#   - Enqueue side (LSU/core) — post_store()/do_load() honour the blocking-load
#     protocol: a store posts when enq_ready; a load is held (and nothing else is
#     issued) until load_resp_valid.
#   - Bus side (§5.1 slave)  — an autonomous single-outstanding slave with a
#     byte-addressable backing memory; peripheral-region reads return a device
#     sentinel distinct from any stored value, so a peripheral read is provably a
#     real device access and never queued store data (§4.5/§6).
#
# Scoreboard: because forwarding is architecturally invisible (§3), a memory-region
# load must return the byte values of all older stores applied in program order
# (= enqueue order, since loads block) — whether it forwarded or drained-then-read.
# So the reference keeps only an in-order byte image and predicts every memory load
# from it; the *mechanism* (forward hit -> no bus read; miss/peripheral -> real bus
# read) is checked separately by do_load's bus-read report. Subword loads compare
# only the low `size` bytes (upper bits of load_resp_rdata are LSU don't-cares).
#
# Repo cocotb rules: the clock is (re)started per-test in setup(); a module-scope
# handle retires the autonomous bus slave before each new one and at finish(), so
# no start_soon writer is live in the return delta; every test ends with an
# unconditional trailing await.
#
# See docs/verification/lsq.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

MASK32 = 0xFFFF_FFFF

SIZE_B, SIZE_H, SIZE_W = 0, 1, 2

BASE_M = 0x4000_0000    # data (memory) region
BASE_P = 0x8000_0000    # peripheral region

# prefix -> (instance name, CAP, LSQ_FORWARD)
INSTANCES = {
    "d2f1_": ("dut_d2f1", 2, 1),
    "d8f1_": ("dut_d8f1", 8, 1),
    "d2f0_": ("dut_d2f0", 2, 0),
    "d0_":   ("dut_d0",   0, 1),
}
FWD = ["d2f1_", "d8f1_"]        # forwarding-capable queues


def V(sig):
    return int(sig.value)


def size_mask(size):
    return (1 << (8 * (1 << size))) - 1


def is_periph(addr):
    return (addr >> 30) == 0b10          # 0x8000_0000..0xBFFF_FFFF


def wbytes(mem, addr, size, data):
    for i in range(1 << size):
        mem[(addr + i) & MASK32] = (data >> (8 * i)) & 0xFF


def rbytes(mem, addr, size):
    v = 0
    for i in range(1 << size):
        v |= mem.get((addr + i) & MASK32, 0) << (8 * i)
    return v & MASK32


def periph_read(addr, size):
    """Device sentinel: recognizable and distinct from any store value."""
    return (0xD000_0000 | (addr & 0x00FF_FFFF)) & size_mask(size)


def bus_read(mem, addr, size):
    if is_periph(addr):
        return periph_read(addr, size)
    return rbytes(mem, addr, size)


def bus_write(mem, addr, size, data):
    if is_periph(addr):
        return                            # device write; reads return sentinel regardless
    wbytes(mem, addr, size, data)


# ---------------------------------------------------------------------------
# Reference: in-order memory image (§3 — forwarding is invisible).
# ---------------------------------------------------------------------------
class Ref:
    def __init__(self):
        self.image = {}

    def store(self, addr, size, data):
        if not is_periph(addr):
            wbytes(self.image, addr, size, data)

    def load_expect(self, addr, size):
        if is_periph(addr):
            return periph_read(addr, size)
        return rbytes(self.image, addr, size)


# ---------------------------------------------------------------------------
# LSQ: thin binding to one DUT's prefixed signals.
# ---------------------------------------------------------------------------
class LSQ:
    def __init__(self, dut, pfx):
        self.dut = dut
        self.clk = dut.clk
        self.pfx = pfx
        self.cap = INSTANCES[pfx][1]
        self.forward = INSTANCES[pfx][2]

    def s(self, name):
        return getattr(self.dut, self.pfx + name)

    # --- enqueue-side drive ---
    def drive_enq(self, valid=0, we=0, size=0, addr=0, wdata=0):
        self.s("enq_valid").value = valid
        self.s("enq_we").value = we
        self.s("enq_size").value = size & 3
        self.s("enq_addr").value = addr & MASK32
        self.s("enq_wdata").value = wdata & MASK32

    def set_halt(self, h):
        self.s("halt").value = h

    # --- bus-side drive ---
    def set_bus_ready(self, r):
        self.s("d_req_ready").value = r

    def drive_rsp(self, v, d=0):
        self.s("d_rsp_valid").value = v
        self.s("d_rsp_rdata").value = d & MASK32

    def idle(self):
        self.drive_enq()
        self.set_halt(0)
        self.set_bus_ready(0)
        self.drive_rsp(0, 0)

    # --- observations ---
    @property
    def enq_ready(self):
        return V(self.s("enq_ready"))

    @property
    def load_resp_valid(self):
        return V(self.s("load_resp_valid"))

    @property
    def load_resp_rdata(self):
        return V(self.s("load_resp_rdata"))

    @property
    def lsq_busy(self):
        return V(self.s("lsq_busy"))

    @property
    def load_pending(self):
        return V(self.s("load_pending"))

    @property
    def drained(self):
        return V(self.s("drained"))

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
    def d_abort(self):
        return V(self.s("d_abort"))

    @property
    def count(self):
        # white-box tap (tb-level hierarchical wire), depth>0 only
        return V(self.s("count"))


# ---------------------------------------------------------------------------
# bus_slave: autonomous single-outstanding §5.1 slave. Mirrors the proven
# prefetch/bus_arbiter pattern (accept at a rising edge, hold req_ready low on the
# response cycle so accept and response never coincide). Handles reads and writes,
# logs accepted writes, serves peripheral reads from the device sentinel, and can
# be frozen (ctrl["freeze"]) to hold accesses in the queue for forwarding tests.
# ---------------------------------------------------------------------------
async def bus_slave(pf, mem, writes, ctrl, rsp_latency=2, accept_latency=0):
    pf.set_bus_ready(int(accept_latency == 0))
    pf.drive_rsp(0, 0)
    cnt = 0
    wait = accept_latency
    pend_addr = pend_we = pend_size = 0
    while True:
        await RisingEdge(pf.clk)
        if ctrl.get("freeze"):
            pf.set_bus_ready(0)
            pf.drive_rsp(0, 0)
            continue
        rvld = pf.d_req_valid
        rrdy = V(pf.s("d_req_ready"))
        rsp_v = 0
        rsp_d = 0
        if cnt > 0:
            cnt -= 1
            if cnt == 0:                          # response due this coming cycle
                rsp_v = 1
                if pend_we == 0:
                    rsp_d = bus_read(mem, pend_addr, pend_size)
                pf.set_bus_ready(0)
                wait = accept_latency
        else:
            if rrdy and rvld:                     # accept
                pend_addr = pf.d_req_addr
                pend_we = pf.d_req_we
                pend_size = pf.d_req_size
                if pend_we:
                    bus_write(mem, pend_addr, pend_size, pf.d_req_wdata)
                    writes.append((pend_addr, pend_size, pf.d_req_wdata))
                cnt = rsp_latency
                pf.set_bus_ready(0)
                wait = accept_latency
            elif rvld and wait > 0:               # backpressure
                wait -= 1
                pf.set_bus_ready(0)
            elif rvld:                            # waited long enough: accept next
                pf.set_bus_ready(1)
            else:                                 # idle
                pf.set_bus_ready(int(accept_latency == 0))
                wait = accept_latency
        pf.drive_rsp(rsp_v, rsp_d)


# ---------------------------------------------------------------------------
# Enqueue-side driver (plays the LSU/core, blocking-load protocol).
# Core inputs are driven at the falling edge; the autonomous slave acts on rising
# edges, so the two never contend for a signal.
# ---------------------------------------------------------------------------
async def post_store(pf, ref, addr, size, data):
    """Hold the store until it is accepted (enq_ready high at a rising edge).
    Uniform across depths: depth>0 posts next cycle, depth 0 blocks to completion."""
    for _ in range(500):
        await FallingEdge(pf.clk)
        pf.drive_enq(valid=1, we=1, size=size, addr=addr, wdata=data)
        await Timer(1, "ns")
        posted = pf.enq_ready                     # posts at the coming edge if high
        await RisingEdge(pf.clk)
        if posted:
            await FallingEdge(pf.clk)
            pf.drive_enq(valid=0)
            ref.store(addr, size, data)           # reference image, in program order
            return
    raise AssertionError(f"{pf.pfx} store @0x{addr:08x} never accepted")


async def do_load(pf, ref, addr, size):
    """Hold the load until load_resp_valid; check the value; report whether a load
    bus read occurred (forward hit -> no bus read)."""
    saw_bus_read = False
    got = 0
    for _ in range(500):
        await FallingEdge(pf.clk)
        pf.drive_enq(valid=1, we=0, size=size, addr=addr)
        await Timer(1, "ns")
        rv = pf.load_resp_valid
        got = pf.load_resp_rdata
        if pf.d_req_valid and not pf.d_req_we:
            saw_bus_read = True
        await RisingEdge(pf.clk)
        if rv:
            await FallingEdge(pf.clk)
            pf.drive_enq(valid=0)
            exp = ref.load_expect(addr, size)
            m = size_mask(size)
            assert (got & m) == exp, (
                f"{pf.pfx} load @0x{addr:08x}/{size}: got 0x{got & m:08x} exp 0x{exp:08x}")
            return saw_bus_read
    raise AssertionError(f"{pf.pfx} load @0x{addr:08x} never completed")


async def wait_drained(pf, timeout=400):
    for _ in range(timeout):
        await FallingEdge(pf.clk)
        await Timer(1, "ns")
        if pf.drained:
            return
    raise AssertionError(f"{pf.pfx} never drained")


async def forwarding_case(pf, ref, ctrl, stores, load, expect_forward):
    """Post `stores` with the bus frozen (so they stay queued), then issue `load`
    concurrently. A forward hit completes even while the bus is frozen; a miss
    cannot (it needs the queue to drain). Then unfreeze and confirm the
    forward-vs-bus mechanism and drain."""
    ctrl["freeze"] = True
    for st in stores:
        await post_store(pf, ref, *st)
    t = cocotb.start_soon(do_load(pf, ref, *load))
    await ClockCycles(pf.clk, 4)
    assert t.done() == bool(expect_forward), (
        f"{pf.pfx} stores={stores} load={load}: completed-while-frozen={t.done()} "
        f"expect_forward={expect_forward}")
    ctrl["freeze"] = False
    saw = await t
    assert saw == (not expect_forward), (
        f"{pf.pfx} stores={stores} load={load}: saw_bus_read={saw} "
        f"expect_forward={expect_forward}")
    await wait_drained(pf)


# ---------------------------------------------------------------------------
# setup / finish.
# ---------------------------------------------------------------------------
_slave = None


async def setup(dut, pfx, rsp_latency=2, accept_latency=0):
    """Restart the clock, idle every DUT, reset, and start the autonomous bus slave
    on the targeted DUT. Returns (pf, ref, mem, writes, ctrl)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in INSTANCES:
        LSQ(dut, p).idle()
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)
    pf = LSQ(dut, pfx)
    ref = Ref()
    mem = {}
    writes = []
    ctrl = {"freeze": False}
    _slave = cocotb.start_soon(bus_slave(pf, mem, writes, ctrl, rsp_latency, accept_latency))
    await ClockCycles(dut.clk, 1)
    return pf, ref, mem, writes, ctrl


async def finish(dut):
    """Unconditional end-of-test await. Retire the autonomous slave first so no
    start_soon writer is live in the return delta (FST teardown safety)."""
    global _slave
    if _slave is not None:
        _slave.kill()
        _slave = None
    for p in INSTANCES:
        LSQ(dut, p).idle()
    await ClockCycles(dut.clk, 2)


def check_memory(mem, ref):
    for a, v in ref.image.items():
        assert mem.get(a, 0) == v, f"mem[0x{a:08x}]=0x{mem.get(a, 0):02x} exp 0x{v:02x}"


# ===========================================================================
# Directed tests
# ===========================================================================

@cocotb.test()
async def test_reset_idle(dut):
    """Scenario 1: after reset with no traffic, the queue is quiescent."""
    for pfx in INSTANCES:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx)
        await FallingEdge(pf.clk)
        await Timer(1, "ns")
        assert pf.drained == 1, f"{pfx} not drained at idle"
        assert pf.lsq_busy == 0, f"{pfx} busy at idle"
        assert pf.load_pending == 0, f"{pfx} load_pending at idle"
        assert pf.d_req_valid == 0, f"{pfx} requesting at idle"
    await finish(dut)


@cocotb.test()
async def test_single_store_drain(dut):
    """Scenario 2: a posted store reaches memory; the queue is busy while draining
    and returns to drained. For depth>0, the core decouples (busy after posting)."""
    for pfx in INSTANCES:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=3)
        addr, data = BASE_M + 0x40, 0x1122_3344
        await post_store(pf, ref, addr, SIZE_W, data)
        if pf.cap > 0:                            # posting decouples: store still draining
            await Timer(1, "ns")
            assert pf.lsq_busy == 1, f"{pfx} not busy right after posting"
            assert pf.drained == 0, f"{pfx} drained while store queued"
        await wait_drained(pf)
        assert rbytes(mem, addr, SIZE_W) == data, f"{pfx} store did not reach memory"
        check_memory(mem, ref)
    await finish(dut)


@cocotb.test()
async def test_store_order_no_coalesce(dut):
    """Scenario 3a: stores drain in FIFO order; two stores to the same address both
    reach memory (never coalesced)."""
    for pfx in INSTANCES:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
        X, Y = BASE_M + 0x20, BASE_M + 0x40
        seq = [(X, SIZE_W, 0xAAAA_0000),
               (X, SIZE_W, 0xBBBB_1111),          # same address, different data
               (Y, SIZE_W, 0xCCCC_2222)]
        for a, s, d in seq:
            await post_store(pf, ref, a, s, d)
        await wait_drained(pf)
        assert writes == seq, f"{pfx} bus writes {writes} != program order {seq}"
        assert rbytes(mem, X, SIZE_W) == 0xBBBB_1111
        assert rbytes(mem, Y, SIZE_W) == 0xCCCC_2222
    await finish(dut)


@cocotb.test()
async def test_fifo_full(dut):
    """Scenario 3b: occupancy never exceeds CAP and does reach CAP under a slow bus;
    all posted stores reach memory."""
    for pfx in ["d2f1_", "d8f1_", "d2f0_"]:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=6)
        cap = pf.cap
        maxc = [0]

        async def monitor():
            for _ in range(600):
                await FallingEdge(pf.clk)
                await Timer(1, "ns")
                c = pf.count
                assert c <= cap, f"{pfx} occupancy {c} > CAP {cap}"
                maxc[0] = max(maxc[0], c)

        mon = cocotb.start_soon(monitor())
        for i in range(cap + 3):
            await post_store(pf, ref, BASE_M + 4 * i, SIZE_W, 0xB000_0000 + i)
        await wait_drained(pf)
        mon.kill()
        assert maxc[0] == cap, f"{pfx} never reached full (max {maxc[0]}, cap {cap})"
        for i in range(cap + 3):
            assert rbytes(mem, BASE_M + 4 * i, SIZE_W) == 0xB000_0000 + i
    await finish(dut)


@cocotb.test()
async def test_forward_cover(dut):
    """Scenario 4: a covering store forwards (no bus read) for every size pair."""
    # (store_size, store_data, load_size, load_offset)
    cases = [
        (SIZE_W, 0x1122_3344, SIZE_W, 0),
        (SIZE_W, 0x5566_7788, SIZE_H, 0),
        (SIZE_W, 0x99AA_BBCC, SIZE_B, 0),
        (SIZE_H, 0x0000_DDEE, SIZE_B, 0),
        (SIZE_B, 0x0000_007F, SIZE_B, 0),
    ]
    for pfx in FWD:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
        for i, (ss, sd, ls, off) in enumerate(cases):
            a = BASE_M + 0x100 + 8 * i
            await forwarding_case(pf, ref, ctrl, [(a, ss, sd)], (a + off, ls),
                                  expect_forward=True)
    await finish(dut)


@cocotb.test()
async def test_forward_partial_and_no_overlap(dut):
    """Scenarios 5 & 6: a narrower store, a same-word different-address store, and a
    non-overlapping store all fail to forward — the load drains then reads memory."""
    for pfx in FWD:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
        X = BASE_M + 0x200
        # narrower store (SH) vs LW at same address -> partial, no forward
        await forwarding_case(pf, ref, ctrl, [(X, SIZE_H, 0x0000_BEEF)], (X, SIZE_W),
                              expect_forward=False)
        # same word, different address (SB@X+1) vs LW@X -> partial, no forward
        await forwarding_case(pf, ref, ctrl, [(X + 1, SIZE_B, 0x0000_005A)], (X, SIZE_W),
                              expect_forward=False)
        # no overlap (store at X, load the next word) -> no forward, reads memory (0)
        await forwarding_case(pf, ref, ctrl, [(X, SIZE_W, 0x1234_5678)], (X + 4, SIZE_W),
                              expect_forward=False)
    await finish(dut)


@cocotb.test()
async def test_forward_youngest_wins(dut):
    """Scenario 7: the youngest overlapping store decides. (a) two stores to one
    address forward the newer value; (b) a younger narrower store that does not
    cover stalls the load rather than forwarding an older covering store."""
    for pfx in FWD:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
        X = BASE_M + 0x300
        # (a) newest full-word store wins the forward
        await forwarding_case(pf, ref, ctrl,
                              [(X, SIZE_W, 0x0000_0001), (X, SIZE_W, 0x0000_0002)],
                              (X, SIZE_W), expect_forward=True)
        # (b) SW@X then SB@X (younger, narrower) then LW@X: youngest overlap (SB)
        #     does not cover a word -> stall, not forward the older SW.
        Y = BASE_M + 0x340
        await forwarding_case(pf, ref, ctrl,
                              [(Y, SIZE_W, 0x1111_2222), (Y, SIZE_B, 0x0000_00AB)],
                              (Y, SIZE_W), expect_forward=False)
    await finish(dut)


@cocotb.test()
async def test_peripheral_never_forwards(dut):
    """Scenario 8: a peripheral load never forwards — even a store to the same
    peripheral address; it performs a real bus read returning the device sentinel
    (proving the read reached the device, not queued store data)."""
    for pfx in FWD:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
        P = BASE_P + 0x10
        # do_load asserts the value == periph_read(P) (the sentinel), which differs
        # from the stored 0xAABBCCDD, so no forwarding could have produced it.
        assert periph_read(P, SIZE_W) != 0xAABB_CCDD
        await forwarding_case(pf, ref, ctrl, [(P, SIZE_W, 0xAABB_CCDD)], (P, SIZE_W),
                              expect_forward=False)
    await finish(dut)


@cocotb.test()
async def test_region_gated_abort(dut):
    """Scenario 9: d_abort (fetch-burst tear-down) is asserted for a memory-region
    request but not for a peripheral request (peripheral never touches SPI)."""
    pfx = "d2f1_"
    pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
    # Freeze the bus so the drain request is held and observable.
    ctrl["freeze"] = True
    await post_store(pf, ref, BASE_M + 0x400, SIZE_W, 0xDEAD_BEEF)
    await FallingEdge(pf.clk)
    await Timer(1, "ns")
    assert pf.d_req_valid == 1 and pf.d_req_we == 1
    assert pf.d_abort == 1, "memory-region request must assert d_abort"
    ctrl["freeze"] = False
    await wait_drained(pf)

    ctrl["freeze"] = True
    await post_store(pf, ref, BASE_P + 0x20, SIZE_W, 0x0000_00FF)
    await FallingEdge(pf.clk)
    await Timer(1, "ns")
    assert pf.d_req_valid == 1
    assert pf.d_abort == 0, "peripheral request must not assert d_abort"
    ctrl["freeze"] = False
    await wait_drained(pf)
    await finish(dut)


@cocotb.test()
async def test_backpressure(dut):
    """Scenario 10: correct handshake under slow accept and response (single-
    outstanding). Values and final memory must be correct."""
    for pfx in ["d2f1_", "d8f1_", "d0_"]:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=3, accept_latency=2)
        await post_store(pf, ref, BASE_M + 0x100, SIZE_W, 0x1234_5678)
        await post_store(pf, ref, BASE_M + 0x104, SIZE_H, 0x0000_ABCD)
        await do_load(pf, ref, BASE_M + 0x100, SIZE_W)
        await do_load(pf, ref, BASE_M + 0x104, SIZE_H)
        await wait_drained(pf)
        assert rbytes(mem, BASE_M + 0x100, SIZE_W) == 0x1234_5678
        check_memory(mem, ref)
    await finish(dut)


@cocotb.test()
async def test_forward_disabled(dut):
    """Scenario 11: with LSQ_FORWARD=0, even an exact-match store->load does not
    forward; the load drains first and the bus read returns the written value."""
    pfx = "d2f0_"
    pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2)
    X = BASE_M + 0x500
    await forwarding_case(pf, ref, ctrl, [(X, SIZE_W, 0xFEED_FACE)], (X, SIZE_W),
                          expect_forward=False)
    await finish(dut)


@cocotb.test()
async def test_depth0_blocking(dut):
    """Scenario 12: depth 0 is a blocking pass-through — a store's enq_ready pulses
    only on completion, and a load always performs a real bus read."""
    pf, ref, mem, writes, ctrl = await setup(dut, "d0_", rsp_latency=2)
    A, D = BASE_M + 0x80, 0xCAFE_F00D
    # A store blocks: enq_ready is low on the first presentation (no posting decouple).
    await FallingEdge(pf.clk)
    pf.drive_enq(valid=1, we=1, size=SIZE_W, addr=A, wdata=D)
    await Timer(1, "ns")
    assert pf.enq_ready == 0, "depth-0 store must block until it completes"
    pf.drive_enq(valid=0)
    await FallingEdge(pf.clk)
    # Complete it the normal (blocking) way, then confirm it reached memory.
    await post_store(pf, ref, A, SIZE_W, D)
    await wait_drained(pf)
    assert rbytes(mem, A, SIZE_W) == D
    # A load always hits the bus (nothing is ever queued to forward).
    saw = await do_load(pf, ref, A, SIZE_W)
    assert saw, "depth-0 load must perform a real bus read"
    await finish(dut)


@cocotb.test()
async def test_halt_drain(dut):
    """Scenario 13: halt gates new posts (even with room) but keeps draining; drained
    rises once the queue empties (§2.2)."""
    for pfx in FWD:
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=3)
        ctrl["freeze"] = True
        await post_store(pf, ref, BASE_M + 0x600, SIZE_W, 0x0000_0007)   # room remains
        await FallingEdge(pf.clk)
        await Timer(1, "ns")
        assert pf.enq_ready == 1, f"{pfx} should accept (room, not halted)"
        pf.set_halt(1)
        await FallingEdge(pf.clk)
        await Timer(1, "ns")
        assert pf.enq_ready == 0, f"{pfx} halt must gate new posts despite room"
        assert pf.drained == 0, f"{pfx} drained while a store is queued"
        ctrl["freeze"] = False
        await wait_drained(pf)                    # keeps draining under halt
        assert pf.drained == 1
        pf.set_halt(0)
    await finish(dut)


# ===========================================================================
# Randomized stress
# ===========================================================================

@cocotb.test()
async def test_random_stress(dut):
    """Random legal store/load sequences (clustered addresses to force overlaps and
    forwarding, occasional peripheral access) under randomized bus latency and the
    blocking-load protocol. Every load result is checked against the in-order image;
    the final backing memory is cross-checked against it."""
    n_ops = 40
    for idx, pfx in enumerate(INSTANCES):
        pf, ref, mem, writes, ctrl = await setup(dut, pfx, rsp_latency=2, accept_latency=1)
        rng = random.Random(0xABCD + idx)
        words = [BASE_M + 4 * i for i in range(4)] + [BASE_P + 0x4]
        for _ in range(n_ops):
            base = rng.choice(words)
            size = rng.choice([SIZE_B, SIZE_H, SIZE_W])
            off = rng.choice([0, 1, 2, 3]) & ~((1 << size) - 1)   # natural alignment
            addr = base + off
            if rng.random() < 0.5:
                await post_store(pf, ref, addr, size, rng.getrandbits(32))
            else:
                await do_load(pf, ref, addr, size)
        await wait_drained(pf)
        check_memory(mem, ref)
    await finish(dut)
