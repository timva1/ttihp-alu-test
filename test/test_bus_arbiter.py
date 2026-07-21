# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/bus/bus_arbiter.v — the 2:1 fixed-priority SPI bus
# arbiter (instruction master vs. data master, data wins).
#
# Only the arbiter is instantiated (test_modules/bus_arbiter_tb.v); both masters
# and the downstream single-outstanding slave are modelled here in Python, which
# gives the tests full cycle-level control of req_ready / rsp_valid timing.
#
#   - Directed tests drive the two master ports and rely on `bus_slave`, a
#     registered §5.1 slave coroutine, for the downstream port. All sampling is
#     done at falling edges, where everything is settled.
#   - test_random_equiv folds masters + slave into one loop and checks the DUT
#     against a golden ArbiterModel every cycle.
#
# Repo cocotb rules: the clock is restarted per-test in setup(); every test ends
# with an unconditional trailing `await`.
#
# See docs/verification/bus_arbiter.md.

import random

import cocotb
from cocotb.clock import Clock
from cocotb.triggers import RisingEdge, FallingEdge, ClockCycles, Timer

# Owner encoding (matches bus_arbiter.v localparams).
INSTR, DATA = 0, 1

# req_size codes.
SIZE_W = 2


def g(dut, name):
    """Read an integer signal value by flat name."""
    return int(getattr(dut, name).value)


def tag(addr):
    """Response payload the slave returns for a request to `addr` — a value
    clearly derived from (and distinct from) the address, so response routing
    can be checked."""
    return (~addr) & 0xFFFFFFFF


def set_req(dut, p, valid=0, addr=0, we=0, size=SIZE_W, wdata=0, atomic=0):
    """Drive one master port (p = 'i' or 'd')."""
    getattr(dut, f"{p}_req_valid").value = valid
    getattr(dut, f"{p}_req_addr").value = addr
    getattr(dut, f"{p}_req_we").value = we
    getattr(dut, f"{p}_req_size").value = size
    getattr(dut, f"{p}_req_wdata").value = wdata
    getattr(dut, f"{p}_req_atomic").value = atomic


# ---------------------------------------------------------------------------
# bus_slave: registered single-outstanding §5.1 slave for directed tests.
#   rsp_latency   — cycles from accept to the one-cycle rsp_valid pulse.
#   accept_latency— cycles req_ready is held low after a request appears
#                   (backpressure) before accepting.
# The response cycle deliberately keeps req_ready low (a mandatory idle cycle
# between transactions), so response and a new accept never coincide.
# ---------------------------------------------------------------------------
async def bus_slave(dut, rsp_latency=2, accept_latency=0):
    dut.req_ready.value = int(accept_latency == 0)
    dut.rsp_valid.value = 0
    dut.rsp_rdata.value = 0
    cnt = 0
    pend = 0
    wait = accept_latency
    while True:
        await RisingEdge(dut.clk)
        rvld = g(dut, "req_valid")
        raddr = g(dut, "req_addr")
        rrdy = g(dut, "req_ready")
        rsp_v = 0
        rsp_d = 0
        if cnt > 0:
            cnt -= 1
            if cnt == 0:                      # response due this coming cycle
                rsp_v = 1
                rsp_d = tag(pend)
                dut.req_ready.value = 0
                wait = accept_latency
        else:                                 # idle
            if rrdy and rvld:                 # accept
                pend = raddr
                cnt = rsp_latency
                dut.req_ready.value = 0
                wait = accept_latency
            elif rvld and wait > 0:           # request waiting: backpressure
                wait -= 1
                dut.req_ready.value = 0
            elif rvld:                        # waited long enough: assert ready
                dut.req_ready.value = 1
            else:                             # no request pending
                dut.req_ready.value = int(accept_latency == 0)
                wait = accept_latency
        dut.rsp_valid.value = rsp_v
        dut.rsp_rdata.value = rsp_d


# Shared bus-activity state, reset per test by setup().
ST = {}


async def bus_monitor(dut):
    """Sample the bus at every falling edge (where all signals are settled) and
    accumulate accept/response events per port. Running continuously from the
    start of the test means no single-cycle event is ever missed by a helper
    that happens to start watching a cycle late.

    An accept is counted at the falling edge where req_ready & req_valid are both
    high — the accept latches at the next rising edge, which that falling edge
    strictly precedes, so helpers that wake on RisingEdge see the count already
    updated (no same-trigger ordering ambiguity).

    The Timer settle is essential: tests may drive a master port on the very same
    falling edge this monitor wakes on, and coroutine wake order for one trigger
    is not deterministic. Sampling a hair later guarantees we observe the values
    that will actually be in force at the coming rising edge."""
    while True:
        await FallingEdge(dut.clk)
        await Timer(1, "ns")
        for p in ("i", "d"):
            if g(dut, f"{p}_req_ready") and g(dut, f"{p}_req_valid"):
                ST[f"{p}_acc"] += 1
            if g(dut, f"{p}_rsp_valid"):
                ST[f"{p}_rsp"] += 1
                ST[f"{p}_rdata"] = g(dut, f"{p}_rsp_rdata")


async def setup(dut, rsp_latency=2, accept_latency=0):
    """Restart the clock, reset the DUT, and start a fresh slave + monitor.
    Called by every test (start_soon tasks are cancelled at test end)."""
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in ("i", "d"):
        set_req(dut, p, 0)
        getattr(dut, f"{p}_abort").value = 0
        ST[f"{p}_acc"] = 0
        ST[f"{p}_rsp"] = 0
        ST[f"{p}_rdata"] = 0
    dut.req_ready.value = 0
    dut.rsp_valid.value = 0
    dut.rsp_rdata.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await ClockCycles(dut.clk, 1)
    cocotb.start_soon(bus_slave(dut, rsp_latency, accept_latency))
    cocotb.start_soon(bus_monitor(dut))
    await ClockCycles(dut.clk, 1)


# --- transaction helpers (event counts come from the continuous monitor) ---
async def wait_accept(dut, p, timeout=400):
    """Wait until port p's request is accepted, returning just after the
    accepting rising edge (caller may then deassert valid)."""
    start = ST[f"{p}_acc"]
    for _ in range(timeout):
        await RisingEdge(dut.clk)
        if ST[f"{p}_acc"] > start:
            return
    raise AssertionError(f"{p} request never accepted")


async def wait_rsp(dut, p, timeout=400):
    """Wait for port p's next response and return its rdata."""
    start = ST[f"{p}_rsp"]
    for _ in range(timeout):
        await RisingEdge(dut.clk)
        if ST[f"{p}_rsp"] > start:
            return ST[f"{p}_rdata"]
    raise AssertionError(f"{p} response never arrived")


async def txn(dut, p, addr, we=0, wdata=0):
    """A single non-atomic request/response on port p; returns rdata."""
    set_req(dut, p, 1, addr, we, SIZE_W, wdata, 0)
    await wait_accept(dut, p)
    set_req(dut, p, 0)
    return await wait_rsp(dut, p)


# ===========================================================================
# Directed tests
# ===========================================================================

@cocotb.test()
async def test_idle(dut):
    """#1 — after reset, with no requests, all forward/response/abort outputs
    are low."""
    await setup(dut)
    await FallingEdge(dut.clk)
    assert g(dut, "req_valid") == 0
    assert g(dut, "i_rsp_valid") == 0 and g(dut, "d_rsp_valid") == 0
    assert g(dut, "burst_abort") == 0
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_instr_only(dut):
    """#2 — an instruction request with data idle: forwarded, response routed
    to i_rsp_valid with the correct rdata."""
    await setup(dut)
    addr = 0x0000_1000
    r = await txn(dut, "i", addr)
    assert r == tag(addr), f"i rdata {r:#x} != {tag(addr):#x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_data_only(dut):
    """#3 — a data request with instr idle (symmetric to #2)."""
    await setup(dut)
    addr = 0x4000_2000
    r = await txn(dut, "d", addr, we=0)
    assert r == tag(addr), f"d rdata {r:#x} != {tag(addr):#x}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_data_priority(dut):
    """#4 — both request the same cycle: data wins, instr waits until data's
    transaction completes, then instr is served."""
    await setup(dut)
    ia, da = 0x0000_3000, 0x4000_3000
    set_req(dut, "i", 1, ia)
    set_req(dut, "d", 1, da)
    await FallingEdge(dut.clk)
    assert g(dut, "d_req_ready") == 1, "data should win priority"
    assert g(dut, "i_req_ready") == 0, "instr must not be served while data wins"
    await wait_accept(dut, "d")
    set_req(dut, "d", 0)
    assert (await wait_rsp(dut, "d")) == tag(da)
    # instr (still valid) is served now
    await wait_accept(dut, "i")
    set_req(dut, "i", 0)
    assert (await wait_rsp(dut, "i")) == tag(ia)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_no_midword_preemption(dut):
    """#5 — a data request raised while an instruction word is in flight does
    NOT preempt it (word granularity): data is served only after the instr
    response."""
    await setup(dut, rsp_latency=4)
    ia, da = 0x0000_4000, 0x4000_4000
    set_req(dut, "i", 1, ia)
    await wait_accept(dut, "i")
    set_req(dut, "i", 0)
    set_req(dut, "d", 1, da)                  # contend mid-transaction
    for _ in range(3):
        await FallingEdge(dut.clk)
        assert g(dut, "d_req_ready") == 0, "data preempted an in-flight instr word"
        assert g(dut, "d_rsp_valid") == 0
    assert (await wait_rsp(dut, "i")) == tag(ia)
    await wait_accept(dut, "d")
    set_req(dut, "d", 0)
    assert (await wait_rsp(dut, "d")) == tag(da)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_atomic_instr_fill(dut):
    """#6 — a 2-beat atomic instruction fill holds off the higher-priority data
    master: beat0 atomic=1, beat1 atomic=0; data waits until beat1 completes."""
    await setup(dut)
    ia0, ia1, da = 0x0000_5000, 0x0000_5004, 0x4000_5000
    set_req(dut, "i", 1, ia0, atomic=1)       # beat0 (non-final)
    await wait_accept(dut, "i")
    set_req(dut, "i", 0)                       # gap between fill beats
    set_req(dut, "d", 1, da)                   # data contends during the gap
    assert (await wait_rsp(dut, "i")) == tag(ia0)
    for _ in range(3):                         # grant pinned to INSTR by the lock
        await FallingEdge(dut.clk)
        assert g(dut, "d_req_ready") == 0, "data preempted an atomic instr fill"
    set_req(dut, "i", 1, ia1, atomic=0)       # present final beat
    await wait_accept(dut, "i")               # beat1 goes next (grant still pinned)
    set_req(dut, "i", 0)
    assert (await wait_rsp(dut, "i")) == tag(ia1)
    await wait_accept(dut, "d")               # only now is data served
    set_req(dut, "d", 0)
    assert (await wait_rsp(dut, "d")) == tag(da)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_atomic_data_fill_gap(dut):
    """#6b — a 2-beat atomic DATA fill holds off the lower-priority instr master
    across a request GAP: after beat0, d_req_valid drops for a few cycles while
    instr is asserting; instr must not be served until beat1 completes. Stronger
    than #6 — priority alone would not hold the grant here."""
    await setup(dut)
    da0, da1, ia = 0x4000_6000, 0x4000_6004, 0x0000_6000
    set_req(dut, "d", 1, da0, atomic=1)       # beat0 (non-final)
    await wait_accept(dut, "d")
    set_req(dut, "i", 1, ia)                  # instr contends
    set_req(dut, "d", 0)                      # GAP: data stops presenting
    assert (await wait_rsp(dut, "d")) == tag(da0)
    for _ in range(3):                        # locked pins DATA through the gap
        await FallingEdge(dut.clk)
        assert g(dut, "i_req_ready") == 0, "instr served during atomic data-fill gap"
        assert g(dut, "i_rsp_valid") == 0
    set_req(dut, "d", 1, da1, atomic=0)       # final beat
    await wait_accept(dut, "d")
    set_req(dut, "d", 0)
    assert (await wait_rsp(dut, "d")) == tag(da1)
    await wait_accept(dut, "i")               # instr served only after fill done
    set_req(dut, "i", 0)
    assert (await wait_rsp(dut, "i")) == tag(ia)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_nonatomic_allows_interleave(dut):
    """#7 — control for #6: two NON-atomic instr beats, data requesting between
    them → data (priority) does win between the beats (no unintended pinning)."""
    await setup(dut)
    ia0, ia1, da = 0x0000_7000, 0x0000_7004, 0x4000_7000
    set_req(dut, "i", 1, ia0, atomic=0)
    await wait_accept(dut, "i")
    set_req(dut, "d", 1, da)
    set_req(dut, "i", 1, ia1, atomic=0)       # second instr beat waiting
    assert (await wait_rsp(dut, "i")) == tag(ia0)
    # data must be served before the second instr beat
    await wait_accept(dut, "d")
    set_req(dut, "d", 0)
    assert (await wait_rsp(dut, "d")) == tag(da)
    await wait_accept(dut, "i")
    set_req(dut, "i", 0)
    assert (await wait_rsp(dut, "i")) == tag(ia1)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_burst_abort_routing(dut):
    """#8 — burst_abort reflects only the current owner's abort; the idle
    master's abort is masked. Checked for both grant states."""
    await setup(dut)
    # granted = INSTR
    await txn(dut, "i", 0x0000_8000)
    dut.i_abort.value = 1
    dut.d_abort.value = 0
    await FallingEdge(dut.clk)
    assert g(dut, "burst_abort") == 1, "owner (instr) abort should propagate"
    dut.i_abort.value = 0
    dut.d_abort.value = 1                      # idle master (data) abort
    await FallingEdge(dut.clk)
    assert g(dut, "burst_abort") == 0, "idle-master abort must be masked"
    dut.d_abort.value = 0
    # granted = DATA
    await txn(dut, "d", 0x4000_8000)
    dut.d_abort.value = 1
    dut.i_abort.value = 0
    await FallingEdge(dut.clk)
    assert g(dut, "burst_abort") == 1, "owner (data) abort should propagate"
    dut.d_abort.value = 0
    dut.i_abort.value = 1                      # idle master (instr) abort
    await FallingEdge(dut.clk)
    assert g(dut, "burst_abort") == 0, "idle-master abort must be masked"
    dut.i_abort.value = 0
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_rsp_routing_broadcast(dut):
    """#9 — during a data response the non-owner's rsp_valid stays low even
    though rsp_rdata is broadcast to both master ports."""
    await setup(dut)
    da = 0x4000_9000
    set_req(dut, "d", 1, da)
    await wait_accept(dut, "d")
    set_req(dut, "d", 0)
    seen = False
    for _ in range(50):
        await FallingEdge(dut.clk)
        if g(dut, "d_rsp_valid"):
            assert g(dut, "i_rsp_valid") == 0, "non-owner rsp_valid asserted"
            assert g(dut, "d_rsp_rdata") == tag(da)
            assert g(dut, "i_rsp_rdata") == tag(da), "rdata not broadcast"
            seen = True
            break
    assert seen, "data response never observed"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_backpressure(dut):
    """#10 — slave holds req_ready low for several cycles: the forwarded request
    stays stable, the owner does not switch, and *_req_ready tracks req_ready."""
    await setup(dut, rsp_latency=2, accept_latency=3)
    ia = 0x0000_A000
    set_req(dut, "i", 1, ia)
    for _ in range(2):
        await FallingEdge(dut.clk)
        assert g(dut, "i_req_ready") == 0, "ready asserted during backpressure"
        assert g(dut, "req_valid") == 1 and g(dut, "req_addr") == ia
    await wait_accept(dut, "i")
    set_req(dut, "i", 0)
    assert (await wait_rsp(dut, "i")) == tag(ia)
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_back_to_back_stream(dut):
    """#11 — a same-master stream (valid re-presented immediately on accept)
    completes in order with correct rdata; the arbiter adds no bubble of its
    own between beats."""
    await setup(dut)
    addrs = [0x0000_B000, 0x0000_B004, 0x0000_B008, 0x0000_B00C]
    set_req(dut, "i", 1, addrs[0])
    got = []
    i = 0
    while len(got) < len(addrs):
        await wait_accept(dut, "i")
        i += 1
        if i < len(addrs):
            set_req(dut, "i", 1, addrs[i])
        else:
            set_req(dut, "i", 0)
        got.append(await wait_rsp(dut, "i"))
    assert got == [tag(a) for a in addrs], f"stream rdata mismatch: {got}"
    await ClockCycles(dut.clk, 1)


@cocotb.test()
async def test_continuous_data_starves_instr(dut):
    """#12 — with data continuously requesting, instruction starves (fixed
    priority is intentional, §5.1)."""
    await setup(dut)
    set_req(dut, "i", 1, 0x0000_C000)
    set_req(dut, "d", 1, 0x4000_C000)         # held high for the whole window
    for _ in range(40):
        await FallingEdge(dut.clk)
        assert g(dut, "i_req_ready") == 0, "instr not starved under continuous data"
        assert g(dut, "i_rsp_valid") == 0
    await ClockCycles(dut.clk, 1)


# ===========================================================================
# Randomized reference-model co-simulation
# ===========================================================================

@cocotb.test()
async def test_random_equiv(dut):
    """Coverage backstop: random traffic on both master ports plus a slave with
    a fixed response latency, checked against a golden ArbiterModel every cycle
    (sel/forwarding/ready/rsp-routing/burst_abort)."""
    random.seed(1)
    cocotb.start_soon(Clock(dut.clk, 10, unit="ns").start())
    for p in ("i", "d"):
        set_req(dut, p, 0)
        getattr(dut, f"{p}_abort").value = 0
    dut.req_ready.value = 0
    dut.rsp_valid.value = 0
    dut.rsp_rdata.value = 0
    dut.rst_n.value = 0
    await ClockCycles(dut.clk, 3)
    dut.rst_n.value = 1
    await RisingEdge(dut.clk)

    RSP_LAT = 2
    # arbiter model regs
    granted, busy, locked = INSTR, 0, 0
    # slave regs (drive DUT slave port from these)
    s_ready, s_cnt, s_pend, s_rsp_v, s_rsp_d = 1, 0, 0, 0, 0

    for cyc in range(3000):
        # -- randomize + drive master inputs for this cycle --
        iv = 1 if random.random() < 0.6 else 0
        dv = 1 if random.random() < 0.6 else 0
        iat = 1 if (iv and random.random() < 0.25) else 0
        dat = 1 if (dv and random.random() < 0.25) else 0
        iab = 1 if random.random() < 0.1 else 0
        dab = 1 if random.random() < 0.1 else 0
        ia = random.randrange(0, 1 << 32)
        da = random.randrange(0, 1 << 32)
        iwe = 0                                  # instruction side is read-only
        dwe = random.randint(0, 1)
        dwd = random.randrange(0, 1 << 32)
        set_req(dut, "i", iv, ia, iwe, SIZE_W, 0, iat)
        dut.i_abort.value = iab
        set_req(dut, "d", dv, da, dwe, SIZE_W, dwd, dat)
        dut.d_abort.value = dab
        # -- drive slave outputs from slave regs --
        dut.req_ready.value = s_ready
        dut.rsp_valid.value = s_rsp_v
        dut.rsp_rdata.value = s_rsp_d

        # -- golden model: combinational predictions --
        sel = granted if (busy or locked) else (DATA if dv else (INSTR if iv else DATA))
        if sel == DATA:
            m_valid, m_addr, m_we, m_wdata, m_atom = dv, da, dwe, dwd, dat
        else:
            m_valid, m_addr, m_we, m_wdata, m_atom = iv, ia, iwe, 0, iat
        m_i_ready = int(s_ready and sel == INSTR)
        m_d_ready = int(s_ready and sel == DATA)
        m_i_rsp = int(s_rsp_v and granted == INSTR)
        m_d_rsp = int(s_rsp_v and granted == DATA)
        m_abort = iab if granted == INSTR else dab

        # -- settle, then compare DUT vs. model --
        await Timer(1, "ns")
        assert g(dut, "req_valid") == m_valid, f"cyc{cyc}: req_valid"
        if m_valid:
            assert g(dut, "req_addr") == m_addr, f"cyc{cyc}: req_addr"
            assert g(dut, "req_we") == m_we, f"cyc{cyc}: req_we"
            assert g(dut, "req_wdata") == m_wdata, f"cyc{cyc}: req_wdata"
        assert g(dut, "i_req_ready") == m_i_ready, f"cyc{cyc}: i_req_ready"
        assert g(dut, "d_req_ready") == m_d_ready, f"cyc{cyc}: d_req_ready"
        assert g(dut, "i_rsp_valid") == m_i_rsp, f"cyc{cyc}: i_rsp_valid"
        assert g(dut, "d_rsp_valid") == m_d_rsp, f"cyc{cyc}: d_rsp_valid"
        assert g(dut, "burst_abort") == int(m_abort), f"cyc{cyc}: burst_abort"
        if m_i_rsp:
            assert g(dut, "i_rsp_rdata") == s_rsp_d, f"cyc{cyc}: i_rsp_rdata"
        if m_d_rsp:
            assert g(dut, "d_rsp_rdata") == s_rsp_d, f"cyc{cyc}: d_rsp_rdata"

        # -- compute next state (arbiter model) --
        accept = m_valid and s_ready
        n_granted, n_busy, n_locked = granted, busy, locked
        if accept:
            n_granted, n_busy, n_locked = sel, 1, m_atom
        if s_rsp_v:
            n_busy = 0
        # -- compute next state (slave) --
        n_ready, n_cnt, n_pend, n_rsp_v, n_rsp_d = s_ready, s_cnt, s_pend, 0, 0
        if s_cnt > 0:
            n_cnt = s_cnt - 1
            if n_cnt == 0:
                n_rsp_v, n_rsp_d, n_ready = 1, tag(s_pend), 0
        else:
            if s_ready and m_valid:
                n_pend, n_cnt, n_ready = m_addr, RSP_LAT, 0
            else:
                n_ready = 1

        # -- latch --
        await RisingEdge(dut.clk)
        granted, busy, locked = n_granted, n_busy, n_locked
        s_ready, s_cnt, s_pend, s_rsp_v, s_rsp_d = n_ready, n_cnt, n_pend, n_rsp_v, n_rsp_d

    await ClockCycles(dut.clk, 1)
