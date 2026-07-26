`default_nettype none
`timescale 1ns / 1ps

/* Testbench for soc_top — SoC integration (parameters, bus wiring, address
   decode). The build matrix sweeps prefetch/LSQ depth × caches-off/on × core
   arch, plus two orthogonal-axis builds (docs/verification/soc_top.md §9). All
   "caches on" builds use the same preset: 256 B / 2-way / 8 B block /
   WRITEALLOCATE. Keys match rv32soc.py DUTS:

     r_    : RAM_ONLY axis         RAM_ONLY,  subword,    MULTICYCLE, pf2/lsq2, caches off
     s_    : subword-disabled axis FLASH_RAM, no subword, MULTICYCLE, pf2/lsq2, caches off

     m0_/m0c_ : MULTICYCLE pf0/lsq0, caches off / on
     a_ /c_   : MULTICYCLE pf2/lsq2, caches off / on   (a_ = area preset)
     m4_/m4c_ : MULTICYCLE pf4/lsq4, caches off / on

     pl4_/pl4c_ : PIPELINED pf4/lsq4, caches off / on
     pl8_/p_    : PIPELINED pf8/lsq8, caches off / on   (p_ = arch §3 speed preset)

   All builds share clk/rst_n. Each has its own SPI pins (a Python SpiMemSlave in
   test_soc_top.py holds that DUT's program + data), its own UART TX looped back
   to its own RX, and I2C sample inputs driven from Python. */
module soc_top_tb ();

  // Dump waveforms (FST under the Makefile default; pass FST= for real VCD).
  initial begin
    $dumpfile("waves/soc_top_tb.vcd");
    $dumpvars(0, soc_top_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- Per-DUT nets (declared via a helper macro to cut boilerplate) --------
  // The two I2C lines are open-drain: the master pulls low via *_oe, the Python
  // I2CSlave pulls low via slave_*_low, and a released line reads high — so
  // scl_i/sda_i are the wired-AND (matches i2c_master_tb.v). Driving scl_i/sda_i
  // directly would hide the master's own drive from itself; the wired-AND is
  // required for I2C to function at the SoC level.
  `define SOC_NETS(P)                        \
    wire        P``sck;                       \
    wire        P``mosi;                      \
    reg         P``miso;                      \
    wire        P``cs0_n;                     \
    wire        P``cs1_n;                     \
    wire        P``uart_tx;                   \
    wire        P``scl_oe;                    \
    wire        P``sda_oe;                    \
    reg         P``slave_scl_low;             \
    reg         P``slave_sda_low;             \
    wire        P``scl_i = ~(P``scl_oe | P``slave_scl_low); \
    wire        P``sda_i = ~(P``sda_oe | P``slave_sda_low); \
    wire        P``halted;                    \
    wire        P``dbg_fetch_stall;           \
    wire        P``dbg_mem_stall;             \
    wire        P``dbg_lsq_busy;              \
    wire        P``dbg_retire;                \
    wire        P``dbg_rx_valid;              \
    wire        P``dbg_spi_active;

  // ---- Shared port map (uart_rx tied to uart_tx per DUT for loopback) --------
  `define SOC_PORTS(P)                                                      \
      .clk (clk), .rst_n (rst_n),                                           \
      .sck (P``sck), .mosi (P``mosi), .miso (P``miso),                      \
      .cs0_n (P``cs0_n), .cs1_n (P``cs1_n),                                 \
      .uart_tx (P``uart_tx), .uart_rx (P``uart_tx),                         \
      .scl_i (P``scl_i), .sda_i (P``sda_i),                                 \
      .scl_oe (P``scl_oe), .sda_oe (P``sda_oe),                             \
      .halted (P``halted),                                                  \
      .dbg_fetch_stall (P``dbg_fetch_stall), .dbg_mem_stall (P``dbg_mem_stall), \
      .dbg_lsq_busy (P``dbg_lsq_busy), .dbg_retire (P``dbg_retire),         \
      .dbg_rx_valid (P``dbg_rx_valid), .dbg_spi_active (P``dbg_spi_active)

  // ---- One soc_top, caches OFF: parametrized by arch/goal/mem/subword/depth --
  `define SOC_OFF(P, CORE, GOAL, MEM, SUB, D)                              \
    soc_top #(                                                             \
        .CORE_ARCH      (CORE), .OPT_GOAL (GOAL), .MEM_CONFIG (MEM),       \
        .ENABLE_SUBWORD (SUB),  .PREFETCH_DEPTH (D), .LSQ_DEPTH (D)        \
    ) dut_``P ( `SOC_PORTS(P) );

  // ---- One soc_top, caches ON: 256 B / 2-way / 8 B block / WRITEALLOCATE -----
  `define SOC_ON(P, CORE, GOAL, MEM, SUB, D)                               \
    soc_top #(                                                             \
        .CORE_ARCH      (CORE), .OPT_GOAL (GOAL), .MEM_CONFIG (MEM),       \
        .ENABLE_SUBWORD (SUB),  .PREFETCH_DEPTH (D), .LSQ_DEPTH (D),       \
        .ICACHE_SIZE (256), .DCACHE_SIZE (256), .CACHE_WAYS (2),           \
        .CACHE_BLOCK (8), .DCACHE_WRITE_POLICY ("WRITEALLOCATE")           \
    ) dut_``P ( `SOC_PORTS(P) );

  // Nets for every build.
  `SOC_NETS(r_)   `SOC_NETS(s_)
  `SOC_NETS(m0_)  `SOC_NETS(m0c_)
  `SOC_NETS(a_)   `SOC_NETS(c_)
  `SOC_NETS(m4_)  `SOC_NETS(m4c_)
  `SOC_NETS(pl4_) `SOC_NETS(pl4c_)
  `SOC_NETS(pl8_) `SOC_NETS(p_)

  // ---- Orthogonal-axis builds ----------------------------------------------
  `SOC_OFF(r_, "MULTICYCLE", "AREA", "RAM_ONLY",  1, 2)   // RAM_ONLY
  `SOC_OFF(s_, "MULTICYCLE", "AREA", "FLASH_RAM", 0, 2)   // subword disabled

  // ---- Multicycle sweep: pf/lsq {0,2,4} × caches {off, on} ------------------
  `SOC_OFF(m0_,  "MULTICYCLE", "AREA", "FLASH_RAM", 1, 0)
  `SOC_ON (m0c_, "MULTICYCLE", "AREA", "FLASH_RAM", 1, 0)
  `SOC_OFF(a_,   "MULTICYCLE", "AREA", "FLASH_RAM", 1, 2)  // area preset
  `SOC_ON (c_,   "MULTICYCLE", "AREA", "FLASH_RAM", 1, 2)
  `SOC_OFF(m4_,  "MULTICYCLE", "AREA", "FLASH_RAM", 1, 4)
  `SOC_ON (m4c_, "MULTICYCLE", "AREA", "FLASH_RAM", 1, 4)

  // ---- Pipeline sweep: pf/lsq {4,8} × caches {off, on} ----------------------
  `SOC_OFF(pl4_,  "PIPELINED", "SPEED", "FLASH_RAM", 1, 4)
  `SOC_ON (pl4c_, "PIPELINED", "SPEED", "FLASH_RAM", 1, 4)
  `SOC_OFF(pl8_,  "PIPELINED", "SPEED", "FLASH_RAM", 1, 8)
  `SOC_ON (p_,    "PIPELINED", "SPEED", "FLASH_RAM", 1, 8)  // arch §3 speed preset

endmodule

`default_nettype wire
