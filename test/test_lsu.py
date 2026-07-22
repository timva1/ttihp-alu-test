# SPDX-License-Identifier: Apache-2.0
#
# Verification for src/core/lsu.v — combinational load/store unit.
#
# A Python golden model (`golden`) reimplements the full output contract from
# docs/microarchitecture/lsu.md and is compared against the RTL across the three
# parameter configurations instantiated in lsu_tb.v:
#     'frs' = FLASH_RAM, ENABLE_SUBWORD=1  (baseline; code-region store faults)
#     'rrs' = RAM_ONLY,  ENABLE_SUBWORD=1  (code-region store legal)
#     'frw' = FLASH_RAM, ENABLE_SUBWORD=0  (load extender removed)
#
# The DUT is purely combinational (no clock), so tests drive the shared inputs,
# settle with Timer, and compare every instance against the model. Directed
# tests target specific behaviours; test_fuzz randomizes all inputs. Every test
# ends with an unconditional trailing `await` per the repo's cocotb rules.

import random

import cocotb
from cocotb.triggers import Timer

MASK32 = 0xFFFF_FFFF

# ---- size encodings (mem_size) ----
SIZE_B, SIZE_H, SIZE_W = 0b00, 0b01, 0b10

# ---- region bases (addr[31:30]) ----
CODE = 0x0000_0000  # region 00
DATA = 0x4000_0000  # region 01
PERIPH = 0x8000_0000  # region 10
RESERVED = 0xC000_0000  # region 11

# suffix -> (mem_config, enable_subword)
CONFIGS = {
    "frs": ("FLASH_RAM", 1),
    "rrs": ("RAM_ONLY", 1),
    "frw": ("FLASH_RAM", 0),
}

# All output signals (base names; the TB suffixes each with _frs/_rrs/_frw).
OUTPUTS = [
    "mem_misaligned", "mem_region_fault", "mem_accept", "load_valid",
    "load_result", "enq_valid", "enq_we", "enq_size", "enq_addr", "enq_wdata",
]


def sext(val, width):
    if val & (1 << (width - 1)):
        return (val - (1 << width)) & MASK32
    return val & MASK32


# ---------------------------------------------------------------------------
# Golden model — the full output bundle from docs/microarchitecture/lsu.md.
# ---------------------------------------------------------------------------
def golden(inp, mem_config, subword):
    mem_en = inp["mem_en"]
    mem_write = inp["mem_write"]
    size = inp["mem_size"]
    unsigned = inp["mem_unsigned"]
    addr = inp["addr"] & MASK32
    wdata = inp["wdata"] & MASK32
    enq_ready = inp["enq_ready"]
    resp_valid = inp["load_resp_valid"]
    rdata = inp["load_resp_rdata"] & MASK32

    misaligned = ((size == SIZE_W and (addr & 0b11) != 0)
                  or (size == SIZE_H and (addr & 0b1) != 0))
    region = (addr >> 30) & 0b11
    reserved = region == 0b11
    store_ro_code = mem_write and region == 0b00 and mem_config == "FLASH_RAM"

    mem_misaligned = int(mem_en and misaligned)
    mem_region_fault = int(mem_en and (reserved or store_ro_code))
    enq_valid = int(mem_en and not mem_misaligned and not mem_region_fault)
    mem_accept = int(enq_valid and enq_ready)

    # Store path: exact passthrough, LSB-aligned, no lane placement.
    enq_we = int(mem_write)
    enq_size = size
    enq_addr = addr
    enq_wdata = wdata

    load_valid = int(resp_valid)
    if subword:
        if size == SIZE_B:
            low = rdata & 0xFF
            load_result = low if unsigned else sext(low, 8)
        elif size == SIZE_H:
            low = rdata & 0xFFFF
            load_result = low if unsigned else sext(low, 16)
        else:  # word
            load_result = rdata
    else:
        load_result = rdata  # extender removed

    return {
        "mem_misaligned": mem_misaligned,
        "mem_region_fault": mem_region_fault,
        "mem_accept": mem_accept,
        "load_valid": load_valid,
        "load_result": load_result,
        "enq_valid": enq_valid,
        "enq_we": enq_we,
        "enq_size": enq_size,
        "enq_addr": enq_addr,
        "enq_wdata": enq_wdata,
    }


# ---------------------------------------------------------------------------
# Drive the shared inputs, settle, and check every config against the model.
# ---------------------------------------------------------------------------
async def check(dut, note="", **inp):
    defaults = dict(
        mem_en=0, mem_write=0, mem_size=SIZE_W, mem_unsigned=0,
        addr=0, wdata=0, enq_ready=0, load_resp_valid=0, load_resp_rdata=0,
    )
    defaults.update(inp)
    inp = defaults

    dut.mem_en.value = inp["mem_en"]
    dut.mem_write.value = inp["mem_write"]
    dut.mem_size.value = inp["mem_size"]
    dut.mem_unsigned.value = inp["mem_unsigned"]
    dut.addr.value = inp["addr"]
    dut.wdata.value = inp["wdata"]
    dut.enq_ready.value = inp["enq_ready"]
    dut.load_resp_valid.value = inp["load_resp_valid"]
    dut.load_resp_rdata.value = inp["load_resp_rdata"]

    await Timer(1, unit="ns")

    for suffix, (mem_config, subword) in CONFIGS.items():
        exp = golden(inp, mem_config, subword)
        for sig in OUTPUTS:
            got = int(getattr(dut, f"{sig}_{suffix}").value)
            assert got == exp[sig], (
                f"[{suffix}] {sig}: got {got:#x} exp {exp[sig]:#x} "
                f"({note}) inputs={inp}"
            )


# ---------------------------------------------------------------------------
# 1. Alignment — sweep size x addr low bits in the data region (isolated from
#    region faults). mem_en=0 must suppress the fault regardless of address.
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_alignment(dut):
    for size in (SIZE_B, SIZE_H, SIZE_W):
        for off in range(4):
            await check(dut, note="align", mem_en=1, mem_size=size,
                        addr=DATA | off, enq_ready=1)

    # mem_en=0: no access issued, so no fault even on a misaligned address.
    for off in range(4):
        await check(dut, note="align-idle", mem_en=0, mem_size=SIZE_W,
                    addr=DATA | off)

    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 2. Region legality — region x op, aligned addresses (isolated from align).
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_region(dut):
    for base in (CODE, DATA, PERIPH, RESERVED):
        for write in (0, 1):
            await check(dut, note="region", mem_en=1, mem_write=write,
                        mem_size=SIZE_W, addr=base, wdata=0xDEAD_BEEF,
                        enq_ready=1)
    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 3. Precise-halt gating — a faulting access never posts, even with room;
#    a legal access tracks enq_ready (full-queue stall vs. accept).
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_gating(dut):
    # Faulting: misaligned word, reserved region, code-region store (FLASH_RAM).
    faulting = [
        dict(mem_en=1, mem_size=SIZE_W, addr=DATA | 0b10),      # misaligned
        dict(mem_en=1, mem_size=SIZE_W, addr=RESERVED),         # reserved
        dict(mem_en=1, mem_write=1, mem_size=SIZE_W, addr=CODE),  # RO code store*
    ]
    for f in faulting:
        # enq_ready=1 must not let a faulting access post (checked vs. model,
        # which forces enq_valid/mem_accept to 0 on a fault).
        await check(dut, note="fault-noready", enq_ready=1, **f)

    # Legal access: enq_ready gates only mem_accept, not enq_valid.
    await check(dut, note="legal-stall", mem_en=1, mem_size=SIZE_W,
                addr=DATA, enq_ready=0)
    await check(dut, note="legal-accept", mem_en=1, mem_size=SIZE_W,
                addr=DATA, enq_ready=1)

    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 4. Store formatting — B/H/W stores pass through exactly (unmasked wdata).
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_store_formatting(dut):
    for size, addr in ((SIZE_B, DATA | 0b11), (SIZE_H, DATA | 0b10),
                       (SIZE_W, DATA)):
        await check(dut, note="store-fmt", mem_en=1, mem_write=1,
                    mem_size=size, addr=addr, wdata=0x8899_AABB, enq_ready=1)
    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 5. Load extension — random rdata x size x unsigned on the subword configs.
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_load_extension(dut):
    random.seed(5)
    for _ in range(200):
        rdata = random.getrandbits(32)
        size = random.choice((SIZE_B, SIZE_H, SIZE_W))
        unsigned = random.getrandbits(1)
        await check(dut, note="load-ext", mem_en=1, mem_size=size,
                    mem_unsigned=unsigned, addr=DATA,
                    load_resp_valid=1, load_resp_rdata=rdata, enq_ready=1)
    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 6. Subword disabled — frw returns rdata verbatim for any size/sign.
#    (Checked implicitly by `check` against the frw golden; this test makes the
#    intent explicit with a directed sweep of the corner sizes.)
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_subword_disabled(dut):
    for size in (SIZE_B, SIZE_H, SIZE_W):
        for unsigned in (0, 1):
            await check(dut, note="nosub", mem_en=1, mem_size=size,
                        mem_unsigned=unsigned, addr=DATA,
                        load_resp_valid=1, load_resp_rdata=0xF00D_8001,
                        enq_ready=1)
    await Timer(1, unit="ns")


# ---------------------------------------------------------------------------
# 7. Fuzz — randomize all inputs against the full golden model, all configs.
# ---------------------------------------------------------------------------
@cocotb.test()
async def test_fuzz(dut):
    random.seed(1234)
    for _ in range(2000):
        await check(
            dut, note="fuzz",
            mem_en=random.getrandbits(1),
            mem_write=random.getrandbits(1),
            mem_size=random.choice((SIZE_B, SIZE_H, SIZE_W, 0b11)),
            mem_unsigned=random.getrandbits(1),
            addr=random.getrandbits(32),
            wdata=random.getrandbits(32),
            enq_ready=random.getrandbits(1),
            load_resp_valid=random.getrandbits(1),
            load_resp_rdata=random.getrandbits(32),
        )
    await Timer(1, unit="ns")
