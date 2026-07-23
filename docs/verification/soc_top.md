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

1. **Smoke / bring-up.** After reset, a program reads `SYS_ID` and stores it as
   the signature; the bench checks it equals the fingerprint of the
   instantiated parameters. A trivial `LUI/ADDI → SW → EBREAK` program halts
   with the expected signature. Confirms fetch→decode→exec→mem→wb→halt and the
   whole instruction/data/peripheral fabric are connected.
2. **ALU & immediates.** Directed program exercising
   `ADD/SUB/AND/OR/XOR/SLL/SRL/SRA/SLT/SLTU` and the `-I` forms plus `LUI`,
   `AUIPC`; each writes a signature word compared against a Python golden value.
3. **Loads / stores.** `SW/LW` round-trip; with `ENABLE_SUBWORD=1`,
   `SB/SH/LB/LBU/LH/LHU` byte-lane extract and sign/zero-extension; store→load
   forwarding (`SW` then `LW` of the same address); posted-store drain
   (`dbg_lsq_busy` asserts while stores drain, `halted` only after).
4. **Control flow.** All six branches taken and not-taken, `JAL`, `JALR`, and a
   directed `JALR`-to-odd-address test verifying bit 0 is cleared (not a halt).
5. **Halt causes (§2.2).** Illegal opcode; misaligned `LW`/`SW`/`LH`; a subword
   op with `ENABLE_SUBWORD=0`; store to the read-only code region under
   `FLASH_RAM`; reserved-region access; `ECALL`/`EBREAK`. Each must assert
   `halted` precisely, with no younger instruction retiring and no bogus
   signature.
6. **Peripheral integration.**
   - **UART:** program writes `UART_DATA`; the bench decodes the `uart_tx` pin
     at the configured baud (`UART_DIV`) and checks the byte; a tx→rx loopback
     variant polls `UART_STATUS.rx_valid` and reads the byte back through
     `UART_DATA`.
   - **SPI_DIV:** a program write to `SPI_DIV` observably changes the SCK
     period on the next CS assertion.
   - **I2C:** a `START / WRITE / STOP` sequence driven by the program is
     observed by a light Python I2C slave (checks address/data bytes, ACK/NACK
     into `I2C_STATUS.nack`, and `busy` polling).
7. **Debug pins (§7).** `dbg_spi_active` during a bus access; `dbg_retire`
   toggles once per retired instruction; `dbg_fetch_stall` during a starved
   fetch; `dbg_mem_stall` during a load wait; `dbg_lsq_busy` during posted
   stores; `halted` rise after drain.
8. **Config cross-section (§9.3, representative).** All `MULTICYCLE` (PIPELINED
   elaborates empty), all `PREFETCH_DEPTH=2`/`LSQ_DEPTH=2`. Four concrete DUTs
   in the tb cover the architecturally-visible axes plus one cached build:
   - `a` — area preset: `FLASH_RAM`, `ENABLE_SUBWORD=1`, caches off
   - `r` — `RAM_ONLY`, `ENABLE_SUBWORD=1`, caches off
   - `c` — cached: `FLASH_RAM`, 256 B / 2-way / 8 B block, `WRITEALLOCATE`
   - `s` — `ENABLE_SUBWORD=0` (subword-disabled halt path)

   The config-sensitive scenarios (ALU, load/store, subword) run on `a`/`r`/`c`
   asserting the **same** expected constants — that identity *is* the "identical
   architectural results across configs" check; only cycle counts differ. The
   self-modifying-code carve-out (`ICACHE_SIZE > 0` on writable code) is excluded
   per §3/§5.4. Prefetch/LSQ **depth** variation (0 vs 2) and `WRITETHROUGH` vs
   `WRITEALLOCATE` are non-architectural (cycle-count only) and left to a
   regression sweep; the PIPELINED core is future work.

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
- **PIPELINED core (§4.3)** — unimplemented; its generate branch elaborates
  empty.
- **Gate-level (§9.5)** — the standard TT `GATES=yes` flow post-hardening.

## Exit criterion (build-module)

The bench **runs cleanly** (completes with no simulator/teardown error) on at
least the smoke test and one full cross-section pass. Pass/fail is reported;
root-causing failures is the separate verify-module workflow.
