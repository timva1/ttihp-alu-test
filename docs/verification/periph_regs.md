# `periph_regs.v` — verification plan

Verifies the implementation contract in
`docs/microarchitecture/periph_regs.md` (which refines `docs/architecture.md`
§6, §6.4, §5.1, §8). Run with `make -B test_periph_regs`.

## Method

**cocotb**, not UVM. `periph_regs` is a single module; its "submodules"
(`uart.v`, `i2c_master.v`) are **mocked through input ports** — `uart_rdata` /
`i2c_rdata` are driven by the bench, and `uart_access` / `i2c_access` are
observed as outputs. That is not integrating >2 independently-developed
submodules, so a cocotb bench with a small Python reference model is the right
tool. The real peripherals are verified in their own benches
(`test_uart.py`, `test_i2c_master.py`).

The module is tiny and fully deterministic, so verification is directed +
full-enumeration where the space is small (all 16 region codes; all defined
offsets), backed by a randomized cross-check against a Python reference model.

## Scaffolding

`test/test_modules/periph_regs_tb.v` instantiates three `periph_regs`:

- **`dut`** — default parameters; the target of all behavioral tests. The bus
  slave port (`req_*` / `rsp_*`) is driven from Python; `uart_rdata` /
  `i2c_rdata` are driven as mock read buses; `uart_access` / `i2c_access`,
  `periph_addr/we/wdata`, `spi_div`, and `rsp_*` are observed.
- **`dut_area`** and **`dut_speed`** — two extra instances with distinct
  explicit parameter sets (the §3 area and speed tape-out presets), wired only
  for a `SYS_ID` read-back. This checks the fingerprint encoding across configs
  **without a second make invocation** (the reset/idle bus values are enough to
  read a constant register).

`test/test_periph_regs.py` holds the tests plus a **Python reference model**:
given `region/addr/we/wdata` and the mock `uart_rdata`/`i2c_rdata`, it predicts
the strobes, the 1-cycle `rsp_valid`, and the registered `rsp_rdata`. `SYS_ID`
expected values are computed from the documented bit map.

### Helpers

- `reset(dut)` — assert `rst_n` low, restart the clock (per-test, per repo
  rule), release reset.
- `bus_access(dut, addr, we, wdata)` — drive one accepted request for a cycle,
  then capture `rsp_valid`/`rsp_rdata` on the following edge; returns the
  response and the strobe/`periph_*` values sampled during the access cycle.
- `expected_sys_id(params)` — build the 32-bit `SYS_ID` from a param dict.

## Scenarios

1. **Reset** — after reset `rsp_valid==0`, `req_ready==1`, `spi_div` ==
   `SPI_CLK_DIV_RST`, and a read of `0x20` returns the reset divisor.
2. **Coarse decode → strobe routing** — enumerate all 16 `req_addr[7:4]`
   codes: exactly one of `uart_access`/`i2c_access` pulses for `0x0`/`0x1`,
   neither pulses for SPI/SYS/undefined, each strobe is one cycle and only on an
   accepted request.
3. **Strobe payload broadcast** — `periph_addr==req_addr[3:0]`,
   `periph_we==req_we`, `periph_wdata==req_wdata` for every region (both
   peripherals see the same payload; only the strobe differs).
4. **Read mux + 1-cycle `rsp_valid`** — for UART, I2C, `SPI_DIV`, `SYS_ID`, and
   an undefined offset: drive a read, assert `rsp_valid` pulses exactly one
   cycle later and `rsp_rdata` equals the expected source (mock
   `uart_rdata`/`i2c_rdata`; `{24'b0, spi_div}`; `sys_id`; `0` for undefined).
5. **Write completion** — a write to each region yields a single `rsp_valid`
   "write complete" pulse; an undefined-offset write is a silent no-op that
   still responds (no halt, no hang).
6. **`SPI_DIV` write / read-back / 0-clamp** — write nonzero → read-back matches
   and `spi_div` tracks; write `0` → stored value, read-back, **and** `spi_div`
   all clamp to `1`; a write to `0x24` (`SYS_ID`, read-only) leaves state
   unchanged.
7. **`SYS_ID` encoding** — on `dut_area` and `dut_speed`, read `0x24` and
   compare to `expected_sys_id(params)` from the documented bit map (version in
   [31:24], each field in its slot, reserved [23:17]==0).
8. **Back-to-back / single-outstanding** — a stream of accepted requests each
   produces exactly one `rsp_valid` the following cycle (pulses neither merge
   nor drop); `req_ready` stays `1`.
9. **Idle** — with `req_valid==0`, `rsp_valid` stays low and no strobe pulses.
10. **Randomized cross-check** — random `addr`/`we`/`wdata`/mock-rdata driven
    each cycle against the Python reference model; scoreboard the strobes and
    the registered response.

## cocotb rules (repo conventions, CLAUDE.md)

- Restart the clock in every test's setup (never a module-level
  `_clock_started` guard) — `start_soon` tasks are cancelled at test end.
- Every `@cocotb.test()` ends with an unconditional `await` (e.g.
  `await ClockCycles(dut.clk, 1)`) placed **after** any try/except, so no test
  returns in the same delta as its last signal write (avoids the FST teardown
  segfault).
