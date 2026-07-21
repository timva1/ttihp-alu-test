# `spi_mem_ctrl` verification plan

Verification contract for `src/mem/spi_mem_ctrl.v` (refines
`docs/architecture.md` §9.1). Kept in sync with `test/test_spi_mem_ctrl.py` and
`test/test_modules/spi_mem_ctrl_tb.v`.

## Method

**cocotb**, against a Python golden model. This verifies one module composed
with one *already-verified* submodule (`spi_phy`), not the ">2 independently
developed submodules" case that would call for UVM.

## Harness

- `test/test_modules/spi_mem_ctrl_tb.v` instantiates **two DUTs** so one
  `make -B test_spi_mem_ctrl` build covers both configs: `dut_flash`
  (`MEM_CONFIG="FLASH_RAM"`) and `dut_ram` (`MEM_CONFIG="RAM_ONLY"`). Each
  exposes its own SPI pins and internal-bus port.
- `test/test_spi_mem_ctrl.py` drives the internal-bus slave port and attaches a
  Python SPI memory-slave model to each DUT's pins.
- Repo cocotb rules observed: clock restarted per-test in `setup()`; every test
  ends with an unconditional trailing `await`.

## Golden model (`SpiMemSlave`)

A bit-level SPI mode-0 slave FSM, backed by a `dict` byte-memory, one instance
per chip select:

- Flash DUT: `FLASH` on CS0, `SRAM` on CS1. RAM DUT: single `SRAM` on CS0.
- CS falling → start a transaction on the low chip; reset byte/bit counters.
- Sample MOSI on rising SCK, drive MISO on falling SCK (mode-0), MSB-first.
- Byte 0 = opcode (assert `03h` read / `02h` write), bytes 1–3 = 24-bit
  address (MSB-first), bytes 4+ = data. Read → drive `mem[addr]` bytes with
  `addr` auto-incrementing (24-bit wrap), so a CS-held continuation streams the
  next word. Write → capture MOSI into `mem[addr++]`.
- CS rising → end transaction. A continuation is observed as "CS stayed low and
  more data was clocked past a word boundary"; a break is observed as CS rising
  then a fresh command.
- Records per transaction: chip, opcode, start address, byte count — so tests
  assert exactly which command/address/CS the controller emitted and whether a
  burst continued.

Little-endian byte order (SPI address A = least-significant byte) matches the
RTL: read byte from A → `rsp_rdata[7:0]`; write sources `wdata[7:0]` first.

## Scenarios

1. **Read word/half/byte** — opcode `03h`, 24-bit address MSB-first, N data
   bytes, `rsp_rdata` little-endian, unused upper lanes 0.
2. **Write word/half/byte** — opcode `02h`, address, MOSI bytes little-endian
   into model memory, `rsp_valid` pulse.
3. **Read burst continuation** — consecutive same-CS same-dir requests keep CS
   low, skip cmd+addr (one command, continuous data); contrast a fresh frame.
4. **Write burst continuation (SRAM)** — same, write direction.
5. **Direction-change break** — read then write consecutive addr → CS
   deasserts, new command.
6. **FLASH_RAM region-boundary break** — `0x3FFF_FFFC` (CS0) → `0x4000_0000`
   (CS1): consecutive bus addr, chip switches → burst breaks, right chip each
   word.
7. **RAM_ONLY SPI-addr wrap break** — `0x00FF_FFFC` → `0x0100_0000`
   (SPI `0xFFFFFC` → `0x000000`): low-24 match but the 25-bit carry breaks the
   burst; both words hit the right SPI address.
8. **Non-consecutive / gap break** — same CS/dir, addr skips → break + fresh
   command.
9. **`burst_abort` at word granularity** — asserted during a read burst: the
   in-flight word completes and delivers `rsp_valid` before CS_n rises; the next
   request re-commands.
10. **16 MB aliasing** — `addr[29:24] != 0` reaches the same SPI address (model
    sees `addr[23:0]`), no halt.
11. **CS deselect timing** — between non-continuation frames CS_n stays high
    ≥ 1 SCK period (`2·eff_div` cycles), measured.
12. **CS mapping** — FLASH_RAM: code→CS0, data→CS1. RAM_ONLY: both regions→CS0,
    CS1_n constant 1.
13. **SPI_DIV latching (§6.4)** — change `spi_clk_div` mid-frame → SCK period
    unchanged that frame; new divisor applies at the next CS assertion.
14. **Reset / idle levels** — after reset CS_n high, SCK/MOSI low, `req_ready`
    high, no spurious `rsp_valid`.
15. **Handshake shape** — single-outstanding: `req_ready` low during a transfer,
    `rsp_valid` one-cycle pulse, response always follows an accepted request.
16. **Randomized fuzz** — random {op, size, addr, div, occasional abort}
    sequences vs. the model memory + a read-data scoreboard.

## Coverage rationale

Scenarios 3–9 are the burst state machine — the module's real complexity and
the part §5.2 stresses (the `(CS, SPI-addr)` continuation key, the two boundary
traps, word-granular abort). 1–2 pin down framing/endianness; 11–13 the
CS/divisor timing contracts; 14–16 the bus protocol and broad regression.
