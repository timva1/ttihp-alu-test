# Verification plan — `icache.v` (+ `cache_mem.v`)

Refines `docs/architecture.md` §9 (unit-level: "icache — hit/miss/fill,
direct-mapped vs 2-way LRU eviction, and the documented staleness after a store
to a cached address"). Implementation contract for `test/test_modules/icache_tb.v`
+ `test/test_icache.py`, run via `make -B test_icache`.

## Method

**cocotb** (not UVM): a single module with two *modeled* neighbours, not the
integration of >2 independently-developed submodules (§9). The Python harness
plays both sides of the §5.1 bus the I$ sits on:

- **Upstream master** (mimics `prefetch.v`): drives `req_valid`/`req_addr`
  (word, `we=0`), single-outstanding — asserts a request, waits for `req_ready`,
  then waits for the `rsp_valid` pulse and captures `rsp_rdata`. Also drives
  `abort`.
- **Downstream §5.1 slave** (models the SPI memory behind the arbiter): an
  autonomous registered single-outstanding slave that grants `i_req_ready`,
  returns `i_rsp_rdata = mem(addr)` after a latency, and **logs every accepted
  `(i_req_addr, i_req_atomic)`** so the scoreboard can count downstream requests
  and read back the atomic-beat pattern. `mem` is mutable (for the staleness
  test).
- **Reference cache model** mirrors each DUT's geometry (sets / ways / valid /
  LRU + victim policy) to predict hit vs. miss, the expected word, and the
  expected downstream-request pattern.

`mem(addr)` is a recognizable function of the address so a returned word proves
both its address and its content. Scoring is black-box (returned data +
downstream-request count classify hit/miss); no white-box peeks required.

Repo cocotb rules: the clock is restarted per test in `setup()`; the autonomous
slave is retired in `setup()`/`finish()` so no `start_soon` writer is live in the
return delta; every test ends with an unconditional trailing `await` (`finish`).

## DUTs (instantiated together, prefix-addressed)

| Prefix | `SIZE / WAYS / BLOCK` | Geometry | Exercises |
|---|---|---|---|
| `dm_`  | 32 / 1 / 4 | 8 sets, 1 word/line | direct-mapped, single-word fill, conflict eviction |
| `l4_`  | 32 / 2 / 4 | 4 sets, 1 word/line | 2-way LRU, invalid-way-first, no block effects |
| `l8_`  | 64 / 2 / 8 | 4 sets, 2 words/line | 2-word **atomic** fill, word-select, LRU + block |
| `bp_`  | 0 (bypass) | — | pure pass-through |

All use `ICACHE_MEM_TECH = 0` (FLIPFLOP — the only realized tech; the reserved
techs `$fatal` at elaboration and so are covered by documentation, not a bench).

## Scenarios (→ §9 requirements)

1. **Cold miss → fill → hit** (`dm_`, `l4_`, `l8_`): fetch A (miss issues the
   fill, returns `mem(A)`); refetch A → **hit**, **zero** downstream requests.
2. **Whole-line fill / word-select** (`l8_`): a miss on the line base fills both
   words; the sibling word (`base+4`) then **hits** and returns `mem(base+4)`.
3. **Atomic 2-beat fill** (`l8_`): a miss issues exactly two downstream requests,
   to `base` then `base+4`, with `i_req_atomic = 1` on beat 0 and `0` on beat 1
   (the grant-pin pattern the arbiter relies on, §5.4). `dm_`/`l4_` single-word
   fills carry `i_req_atomic = 0`.
4. **Direct-mapped conflict** (`dm_`): A then B (same set, different tag) evicts
   A; refetch A **misses** again (re-fills).
5. **2-way LRU eviction** (`l4_`): fill both ways with A,B (invalid-way-first);
   touch A (B becomes LRU); C misses → evicts **B** (LRU), keeps A. Afterward
   **A hits, B misses**. Confirms LRU chooses least-recently-used, not A.
6. **Staleness — the never-stale assumption made observable** (I$-specific): fetch
   A (caches `v0`); mutate the downstream `mem` so `A→v1`; refetch A → **still
   `v0`** (hit, incoherent by construction). Then **reset** → fetch A → `v1`
   (cold reload). Directly exercises §5.4's no-`FENCE.I` caveat.
7. **Reset clears the cache**: after caching lines, pulse `rst_n` low; every
   subsequent fetch **misses** (valid mass-clear).
8. **Abort gating**: (a) idle with a held burst and `abort=1` → `i_abort=1`
   (propagates); (b) `abort=1` asserted **mid-fill** → `i_abort` stays **0**
   across `S_FILL_REQ`/`S_FILL_RSP`, and the fill still completes with exactly
   **one** upstream `rsp`.
9. **Bypass** (`bp_`): `req_*`→`i_req_*` and `i_rsp_*`→`rsp_*` pass through;
   `i_abort==abort`, `i_req_atomic==0`; no caching (a refetch still issues a
   downstream request).
10. **Latency/backpressure fuzz** (all cache DUTs): a randomized fetch stream over
    a small address space, with randomized downstream accept/response delays. The
    reference model cross-checks hit/miss classification (downstream-request
    count + atomic pattern) and returned data on every fetch, and asserts the
    upstream stays single-outstanding (no second accept while busy).

## Coverage

Every fetch is scored for data correctness and hit/miss classification; directed
tests pin the §9 corners (DM vs. 2-way LRU eviction, atomic multi-word fills, the
observable staleness, reset clear, abort gating, bypass); the fuzz stream gives
breadth across latencies and access patterns on all cache geometries. Exit
criterion (build-module step 8): the bench *runs* cleanly (no simulator/teardown
error); pass/fail is reported, root-causing deferred to verify-module.
