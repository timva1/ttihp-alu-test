# Verification plan — `lsu.v`

Verifies `src/core/lsu.v` against its contract in
`docs/microarchitecture/lsu.md` (refining `docs/architecture.md` §4.1, §4.5,
§5.1, §2.2). This is the durable reference the test code tracks.

## Approach: cocotb + golden model (not UVM)

The LSU is a single combinational module with no independently-developed
submodules to integrate, so a directed + golden-model cocotb bench is the right
tool (UVM is reserved for integrating >2 submodules). Run via
`make -B test_lsu` (`test/test_modules/lsu_tb.v` + `test/test_lsu.py`).

Because the DUT is purely combinational, tests drive inputs, settle with
`Timer`, and compare — no clock is started (nothing in the DUT is
edge-triggered), and every test ends with an unconditional trailing `await`
per the repo's cocotb rules.

### Parameter matrix

Icarus fixes params at compile time, so `lsu_tb.v` instantiates the needed
configs side-by-side over one shared input bus; the Python model checks each
instance per drive:

| Suffix | `MEM_CONFIG` | `ENABLE_SUBWORD` | Exercises |
|---|---|---|---|
| `frs` | `"FLASH_RAM"` | 1 | baseline; code-region store faults; subword extend |
| `rrs` | `"RAM_ONLY"` | 1 | code-region store legal; subword extend |
| `frw` | `"FLASH_RAM"` | 0 | extender removed (loads word-only) |

A Python `golden()` reimplements the full output bundle from the microarch
contract; every drive checks all three instances against it.

## Scenarios

1. **Alignment** (`test_alignment`) — sweep `size × addr[1:0]` in the data
   region (to isolate from region faults): word faults unless `addr[1:0]==00`,
   halfword unless `addr[0]==0`, byte never faults. Confirm `mem_misaligned`
   drops `enq_valid`, and that `mem_en==0` suppresses the fault regardless of
   address.

2. **Region legality** (`test_region`) — golden table over
   `region ∈ {00,01,10,11} × {load,store} × MEM_CONFIG`, aligned addresses:
   reserved always faults; code faults on store under `FLASH_RAM` only (legal
   under `RAM_ONLY`); data/peripheral always legal. Faulting cases drive
   `enq_valid==0`.

3. **Precise-halt gating** (`test_gating`) — every faulting case gives
   `enq_valid==0` and `mem_accept==0` even with `enq_ready==1` (never posts);
   a legal access gives `enq_valid==1`, with `mem_accept` tracking `enq_ready`
   (full-queue stall vs. accept).

4. **Store formatting** (`test_store_formatting`) — B/H/W stores pass
   `enq_we/enq_size/enq_addr/enq_wdata` through exactly (`enq_wdata==wdata`
   unmasked), confirming zero subword store cost / no lane placement.

5. **Load extension** (`test_load_extension`) — random `load_resp_rdata ×
   size × unsigned` on the subword configs: LB/LBU/LH/LHU sign/zero-extend,
   LW passes through; `load_valid` mirrors `load_resp_valid`.

6. **Subword disabled** (`test_subword_disabled`) — on `frw`,
   `load_result == load_resp_rdata` for any input (extender removed).

7. **Fuzz** (`test_fuzz`) — randomized drive of all inputs vs. the full golden
   model across all configs, N iterations, catching interaction bugs the
   directed cases miss.

Coverage is exhaustive on the small structured spaces (size×align,
region×op×config) and fuzzed on the data paths.
