# `soc_top` verification plan

Refines `docs/architecture.md` §9 (items 2 "core level", 3 "config matrix") for
the SoC integration module. Tracks `docs/microarchitecture/soc_top.md`.

## Approach — cocotb (methodology override)

`soc_top` integrates many independently-developed submodules, which is the
nominal trigger for UVM. **Overridden to cocotb** because the environment is
Icarus-only (no UVM-capable simulator), §9 specifies the cocotb signature+EBREAK
convention, and every existing submodule bench is cocotb — so this bench reuses
that infrastructure directly.

- **Toplevel:** `test/test_modules/soc_top_tb.v` instantiates `soc_top`, dumps
  waveforms, and exposes the SPI/UART/I2C/status pins. Run with
  `make -B test_soc_top` (drives `test/test_soc_top.py`). Parameters are passed
  via the tb wrapper; the config cross-section is realized as separate tb
  variants or `defparam`/parameter-override toplevels as needed.
- **External memory model:** the `SpiMemSlave` behavioral SPI slave from
  `test_spi_mem_ctrl.py` (03h read / 02h write, 24-bit address, burst
  continuation, CS0/CS1 per `MEM_CONFIG`, 16 MB aliasing) is promoted to a
  shared helper and attached to the DUT's SPI pins. It holds the **program
  image** in the code region (CS0) and serves the data region as SRAM
  (CS1 under `FLASH_RAM`, CS0 under `RAM_ONLY`).
- **Program encoding:** a small **in-test Python RV32 encoder** (helper
  functions emitting instruction words) builds the directed programs — no
  external toolchain dependency, portable in CI. (riscv-arch-test compliance,
  which needs `gcc -march=rv32e`, is out of scope here — see below.)
- **Run/observe convention (§9.2):** each test preloads the program, releases
  reset, and **waits for the `halted` pin** — which asserts only after the LSQ
  drains (§2.2), so the signature is guaranteed visible — then reads back the
  signature the program wrote to a fixed data address in `SpiMemSlave`.
  Peripheral behavior is checked both by the program reading MMIO and by
  bench-side pin decoders.

## Scenarios

Implemented tests are named in parentheses (`test_soc_top.py`); a `{cfg}` suffix
means one instance per config in the axis (see §8).

1. **Smoke / bring-up** (`test_sysid_{a,r,c,s,p}`). After reset, a program reads
   `SYS_ID` and stores it as the signature; the bench checks it equals the
   fingerprint of the instantiated parameters. A trivial `LUI/ADDI → SW →
   EBREAK` program halts with the expected signature. Confirms
   fetch→decode→exec→mem→wb→halt and the whole instruction/data/peripheral
   fabric are connected.
2. **ALU & immediates** (`test_alu_{a,r,c,p}`, `test_alu_ext_{a,r,c,p}`).
   Directed programs exercising `ADD/SUB/AND/OR/XOR` (base) and
   `SLL/SRL/SRA/SLT/SLTU` plus the `-I` forms (`SLLI/SRLI/SRAI/SLTI/SLTIU/
   XORI/ORI`) and `LUI`, `AUIPC` (ext); each writes a signature word compared
   against a Python golden value. The signed-vs-unsigned `SLT/SLTU` pair and
   arithmetic-vs-logical `SRA/SRL` on a negative operand are checked explicitly.
3. **Loads / stores** (`test_loadstore_{a,r,c,p}`, `test_subword_{a,r,c,p}`,
   `test_subword_half_{a,r,c,p}`). `SW/LW` round-trip and store→load forwarding
   (`SW` then `LW` of the same address); with `ENABLE_SUBWORD=1`,
   `SB/LB/LBU` and `SH/LH/LHU` byte/half-lane extract and sign/zero-extension.
   Posted-store drain is covered by scenario 7 (`dbg_lsq_busy`).
4. **Control flow** (`test_branches`, `test_branch_matrix_{a,r,c,p}`,
   `test_jal_jalr`). All six branches taken and not-taken; the `BLTU/BGEU`
   operands are chosen so the signed and unsigned verdicts differ (a
   signed/unsigned mix-up flips the stored value). `JAL`, `JALR`, and a directed
   `JALR`-to-odd-address test verifying bit 0 is cleared (not a halt).
5. **Halt causes (§2.2).** Illegal opcode (`test_halt_illegal`); misaligned `LW`
   (`test_halt_misaligned`), `SW` (`test_halt_misaligned_store`), `LH`
   (`test_halt_misaligned_lh`); a subword op with `ENABLE_SUBWORD=0`
   (`test_halt_subword_disabled`); store to the read-only code region under
   `FLASH_RAM` (`test_halt_store_ro_code`) and its `RAM_ONLY` positive mirror
   where the same store *succeeds* (`test_ramonly_writable_code`);
   reserved-region access (`test_halt_reserved`); `ECALL` (`test_halt_ecall`;
   `EBREAK` is the terminator of every program). Each must assert `halted`
   precisely, with no bogus signature.
6. **Peripheral integration.**
   - **UART:** a tx→rx loopback (`test_uart_loopback`) polls
     `UART_STATUS.rx_valid` and reads the byte back through `UART_DATA`; a
     tx-pin decode (`test_uart_tx_decode`) programs a short `UART_DIV`, writes
     `UART_DATA`, and decodes the `uart_tx` pin at that baud with the reusable
     `UartRxModel`, checking the byte and stop bit.
   - **SPI_DIV** (`test_spi_div_change`): a program write to `SPI_DIV` observably
     changes the SCK period — the bench records SCK-rising deltas and confirms
     both the reset period (8) and the new period (`2·div`) appear.
   - **I2C** (`test_i2c_write`, `test_i2c_read`): `START / WRITE / STOP` and
     `START / WRITE(R) / READ_NACK` sequences driven by the program through MMIO
     (with software `busy` polling) are observed by a Python `I2CSlave` (in
     `rv32soc.py`); checks address/data bytes, `I2C_STATUS.nack`, and the read
     data byte through `I2C_DATA`. The tb models the two open-drain lines as a
     wired-AND (`scl_i = ~(scl_oe | slave_scl_low)`), like `i2c_master_tb.v`.
7. **Debug pins (§7)** (`test_debug_taps`). In one load/store run: `dbg_spi_active`
   during a bus access; `dbg_retire` toggles once per retired instruction;
   `dbg_fetch_stall` during a starved fetch; `dbg_mem_stall` during a load wait
   (an *un-forwarded* load, so it reaches the bus); `dbg_lsq_busy` during a
   posted store; and `dbg_lsq_busy` low once `halted` rises (the §2.2 drain gate).
8. **Config cross-section (§9.3, representative).** Five concrete DUTs in the tb
   cover the architecturally-visible axes plus a cached build and the pipelined
   speed build:
   - `a` — area preset: `MULTICYCLE`, `FLASH_RAM`, `ENABLE_SUBWORD=1`, pf2/lsq2, caches off
   - `r` — `MULTICYCLE`, `RAM_ONLY`, `ENABLE_SUBWORD=1`, pf2/lsq2, caches off
   - `c` — cached: `MULTICYCLE`, `FLASH_RAM`, 256 B / 2-way / 8 B block, `WRITEALLOCATE`
   - `s` — `MULTICYCLE`, `ENABLE_SUBWORD=0` (subword-disabled halt path)
   - `p` — **speed build** (arch §3 preset): `PIPELINED`, `OPT_GOAL=SPEED`,
     `FLASH_RAM`, `ENABLE_SUBWORD=1`, `PREFETCH_DEPTH=8`/`LSQ_DEPTH=8`,
     256 B / 2-way / 8 B, `WRITEALLOCATE`

   The config-sensitive scenarios (ALU, load/store, subword) run on `a`/`r`/`c`
   **and `p`** asserting the **same** expected constants — that identity *is* the
   "identical architectural results across configs" check (now including
   MULTICYCLE vs PIPELINED); only cycle counts differ. A `p`-only
   hazard-heavy integration test (`test_pipeline_speed_loop`: a dependent
   accumulate chain + a taken back-edge branch and JAL each iteration) exercises
   forwarding and redirect-flush through the pipelined core with pf8/lsq8 + both
   caches. The self-modifying-code carve-out (`ICACHE_SIZE > 0` on writable code)
   is excluded per §3/§5.4. Prefetch/LSQ **depth** variation and `WRITETHROUGH`
   vs `WRITEALLOCATE` beyond these presets are non-architectural (cycle-count
   only) and left to a regression sweep.

## Coverage & checking

- Golden signatures precomputed in Python (small RV32 reference / precomputed
  expected values).
- Bench-side pin decoders for UART (async 8N1 at the divisor), SPI (SCK-period
  measurement), and I2C (a slave state machine).
- Assertions on: the `halted` pin, the signature word(s) in `SpiMemSlave`, and
  observed serial output.
- Repo cocotb rules honored: clock restarted per-test (no module-level
  `_clock_started` guard); every test ends with an unconditional trailing
  `await` after any `try/except`.

## Out of scope for this module bench (future work)

- **riscv-arch-test compliance (§9.4)** — needs `riscv*-gcc -march=rv32e
  -mabi=ilp32e`; deferred to a dedicated compliance flow.
- **Gate-level (§9.5)** — the standard TT `GATES=yes` flow post-hardening.

## Exit criterion (build-module)

The bench **runs cleanly** (completes with no simulator/teardown error) on at
least the smoke test and one full cross-section pass. Pass/fail is reported;
root-causing failures is the separate verify-module workflow.
