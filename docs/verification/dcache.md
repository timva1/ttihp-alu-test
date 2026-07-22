# Verification plan — `dcache.v` (+ shared `cache_mem.v`)

Refines `docs/architecture.md` §9 (unit-level: "dcache — hit/miss/fill and
eviction as above, write-through update-on-hit, plus both `DCACHE_WRITE_POLICY`
values"). Implementation contract for `test/test_modules/dcache_tb.v` +
`test/test_dcache.py`, run via `make -B test_dcache`. Mirrors the already-passing
`test_icache.py` harness (`docs/verification/icache.md`), adding the store path,
the two write policies, and the sub-word lanes.

## Method

**cocotb** (not UVM): a single module with two *modeled* neighbours, not the
integration of >2 independently-developed submodules (§9). The Python harness
plays both sides of the §5.1 data bus the D$ sits on:

- **Upstream master** (mimics `lsq.v`), single-outstanding. A **load** drives
  `req_valid`/`req_addr`/`req_size` (`we=0`), waits for `req_ready`, then for the
  `rsp_valid` pulse, and captures `rsp_rdata`. A **store** drives the same
  handshake with `we=1`/`req_wdata`/`req_size`, and waits for the `rsp_valid`
  write-complete pulse. Also drives `abort`.
- **Downstream §5.1 slave** (`dslave`) — autonomous, single-outstanding, models
  the SPI memory behind the arbiter. It grants `d_req_ready`, and on every
  accepted request **logs `(d_req_addr, d_req_we, d_req_size, d_req_wdata,
  d_req_atomic)`**. For a read it returns `d_rsp_rdata = mem(addr)` after a
  latency; for a store it **applies the write** to `mem` byte-accurately (using
  `d_req_size` + `addr[1:0]`) and returns a write-complete `d_rsp_valid`. `mem`
  is mutable and byte-addressable so the bench can confirm write-through actually
  reached memory.
- **Reference model** (`RefDCache`) mirrors each DUT's geometry (sets / ways /
  valid / tags / LRU + victim policy) **and** the store path (write-through, both
  miss policies, the RMW line update, and the sub-word load/store lanes). For
  every access it predicts hit vs. miss, the returned LSB-aligned word, and the
  expected downstream-request sequence (fills + store posts, with the `atomic`
  pattern).

`mem(addr)` is a recognizable function of the byte address so a returned value
proves both its address and its content; sub-word correctness is checked against
a byte-level reference. Scoring is black-box (returned data + downstream-request
log + backing-memory contents); no white-box peeks required.

Repo cocotb rules: the clock is restarted per test in `setup()`; the autonomous
`dslave` is retired in `setup()`/`finish()` so no `start_soon` writer is live in
the return delta; every test ends with an unconditional trailing `await`
(`finish`).

## DUTs (instantiated together, prefix-addressed)

| Prefix | `SIZE / WAYS / BLOCK` / policy | Geometry | Exercises |
|---|---|---|---|
| `wt_` | 32 / 1 / 4, WRITETHROUGH  | 8 sets, 1 word/line | direct-mapped, no-write-allocate, single-word fill, sub-word |
| `wa_` | 32 / 1 / 4, WRITEALLOCATE | 8 sets, 1 word/line | write-allocate store-miss fill+merge |
| `l8_` | 64 / 2 / 8, WRITEALLOCATE | 4 sets, 2 words/line | 2-way LRU, atomic 2-word fill, word-select, block + sub-word |
| `bp_` | 0 (bypass) | — | pure pass-through (loads + stores) |

All use `DCACHE_MEM_TECH = 0` (FLIPFLOP — the only realized tech; the reserved
techs `$fatal` at elaboration and so are covered by documentation, not a bench).

## Scenarios (→ §9 requirements)

1. **Load: cold miss → fill → hit** (`wt_`, `wa_`, `l8_`): load A misses (issues
   the fill, returns `mem(A)`); reload A → **hit**, **zero** downstream requests.
2. **Whole-line fill / word-select** (`l8_`): a load miss on the line base fills
   both words; the sibling word (`base+4`) then **hits** and returns `mem(base+4)`.
3. **Atomic 2-beat fill** (`l8_`): a load miss issues exactly two downstream
   reads, to `base` then `base+4`, with `d_req_atomic = 1` on beat 0 and `0` on
   beat 1. `wt_`/`wa_` single-word fills carry `d_req_atomic = 0`.
4. **Store hit — update + write-through** (all cache DUTs): preload line (load A),
   then store to A. Verify (a) exactly **one** downstream store post with the
   correct `addr`/`size`/`wdata`, (b) backing `mem` updated byte-accurately,
   (c) a subsequent load A **hits** and returns the *new* value (line was
   RMW-updated), zero further downstream requests.
5. **Store miss, WRITETHROUGH** (`wt_`): store to uncached B → **one** downstream
   store post, `mem` updated, and B is **not** allocated (a following load B
   **misses**, i.e. issues a fill).
6. **Store miss, WRITEALLOCATE** (`wa_`, `l8_`): store to uncached B → a **fill
   burst** followed by a **store post**; `mem` updated; a following load B
   **hits** and returns the stored value (line allocated and merged).
7. **Sub-word stores (RMW)** (all cache DUTs): into a cached word, do `SB` and
   `SH` at each legal `addr[1:0]` offset; verify only the addressed bytes change
   — both in the cached line (observed via a later load) and in backing `mem` —
   and the other bytes are preserved.
8. **Sub-word loads (extract)** (all cache DUTs): `LB`/`LH`/`LW` at each legal
   offset return the correct LSB-aligned bytes with the unused upper lanes 0, on
   both a hit path and a miss (post-fill) path.
9. **Direct-mapped conflict** (`wt_`): loads A then B (same set, different tag)
   evict A; reload A **misses** (re-fills).
10. **2-way LRU eviction** (`l8_`): fill both ways with A,B (invalid-way-first);
    touch one line (via a load hit **and**, in a variant, a store hit — both must
    update LRU); a third line C misses → evicts the **LRU** way, keeps the touched
    one. Confirms LRU chooses least-recently-used and that a store hit counts as a
    touch.
11. **Reset clears the cache**: after caching lines, pulse `rst_n` low; every
    subsequent load **misses** (valid mass-clear).
12. **Abort gating**: (a) idle with a held burst and `abort=1` → `d_abort=1`
    (propagates); (b) `abort=1` asserted **mid-fill** → `d_abort` stays **0**
    across `S_FILL_REQ`/`S_FILL_RSP`, and the fill still completes with exactly
    **one** upstream `rsp`; (c) `abort=1` during a **store post** **is** allowed to
    pass to `d_abort` (a store post is an ordinary single access, not an atomic
    burst).
13. **Bypass** (`bp_`): loads and stores pass `req_*`→`d_req_*` and
    `d_rsp_*`→`rsp_*`; `d_abort==abort`, `d_req_atomic==0`; no caching (a reload
    re-issues a downstream request; a store never allocates).
14. **Latency/backpressure fuzz** (all cache DUTs): a randomized load/store stream
    (mixed sizes, small address space) with randomized downstream accept/response
    delays. `RefDCache` cross-checks hit/miss classification (downstream-request
    count + atomic pattern), returned data, backing-`mem` contents after every
    store, and asserts the upstream stays single-outstanding (no second accept
    while busy).

## Coverage

Every access is scored for data correctness and hit/miss classification, and
every store additionally for write-through-reached-memory and the
downstream-post shape (`addr`/`size`/`wdata`). Directed tests pin the §9 corners
(both `DCACHE_WRITE_POLICY` values, sub-word RMW/extract at every offset, DM vs.
2-way LRU eviction with the touch driven by both a load and a store, atomic
multi-word fills, reset clear, abort gating, bypass); the fuzz stream gives
breadth across latencies, access mixes, and geometries. Exit criterion
(build-module step 8): the bench *runs* cleanly (no simulator/teardown error);
pass/fail is reported, root-causing deferred to verify-module.
