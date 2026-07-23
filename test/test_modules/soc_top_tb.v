`default_nettype none
`timescale 1ns / 1ps

/* Testbench for soc_top — SoC integration (parameters, bus wiring, address
   decode). A representative config cross-section is instantiated so one build
   covers the architecturally-visible axes (docs/verification/soc_top.md §8):

     a_ : area preset      FLASH_RAM, subword,     pf2/lsq2, caches off
     r_ : RAM_ONLY         RAM_ONLY,  subword,     pf2/lsq2, caches off
     c_ : cached build     FLASH_RAM, subword,     pf2/lsq2, 256B/2-way/8B, WRITEALLOCATE
     s_ : subword disabled FLASH_RAM, no subword,  pf2/lsq2, caches off

   All four share clk/rst_n. Each has its own SPI pins (a Python SpiMemSlave in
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
  `define SOC_NETS(P)                        \
    wire        P``sck;                       \
    wire        P``mosi;                      \
    reg         P``miso;                      \
    wire        P``cs0_n;                     \
    wire        P``cs1_n;                     \
    wire        P``uart_tx;                   \
    reg         P``scl_i;                     \
    reg         P``sda_i;                     \
    wire        P``scl_oe;                    \
    wire        P``sda_oe;                    \
    wire        P``halted;                    \
    wire        P``dbg_fetch_stall;           \
    wire        P``dbg_mem_stall;             \
    wire        P``dbg_lsq_busy;              \
    wire        P``dbg_retire;                \
    wire        P``dbg_rx_valid;              \
    wire        P``dbg_spi_active;

  `SOC_NETS(a_)
  `SOC_NETS(r_)
  `SOC_NETS(c_)
  `SOC_NETS(s_)

  // uart_rx is tied to uart_tx per DUT (loopback); .uart_rx(<P>uart_tx) below.

  // ---- a_ : area preset (FLASH_RAM, subword, pf2/lsq2, caches off) ----------
  soc_top #(
      .MEM_CONFIG     ("FLASH_RAM"),
      .ENABLE_SUBWORD (1),
      .PREFETCH_DEPTH (2),
      .LSQ_DEPTH      (2)
  ) dut_a (
      .clk (clk), .rst_n (rst_n),
      .sck (a_sck), .mosi (a_mosi), .miso (a_miso), .cs0_n (a_cs0_n), .cs1_n (a_cs1_n),
      .uart_tx (a_uart_tx), .uart_rx (a_uart_tx),
      .scl_i (a_scl_i), .sda_i (a_sda_i), .scl_oe (a_scl_oe), .sda_oe (a_sda_oe),
      .halted (a_halted),
      .dbg_fetch_stall (a_dbg_fetch_stall), .dbg_mem_stall (a_dbg_mem_stall),
      .dbg_lsq_busy (a_dbg_lsq_busy), .dbg_retire (a_dbg_retire),
      .dbg_rx_valid (a_dbg_rx_valid), .dbg_spi_active (a_dbg_spi_active)
  );

  // ---- r_ : RAM_ONLY (subword, pf2/lsq2, caches off) ------------------------
  soc_top #(
      .MEM_CONFIG     ("RAM_ONLY"),
      .ENABLE_SUBWORD (1),
      .PREFETCH_DEPTH (2),
      .LSQ_DEPTH      (2)
  ) dut_r (
      .clk (clk), .rst_n (rst_n),
      .sck (r_sck), .mosi (r_mosi), .miso (r_miso), .cs0_n (r_cs0_n), .cs1_n (r_cs1_n),
      .uart_tx (r_uart_tx), .uart_rx (r_uart_tx),
      .scl_i (r_scl_i), .sda_i (r_sda_i), .scl_oe (r_scl_oe), .sda_oe (r_sda_oe),
      .halted (r_halted),
      .dbg_fetch_stall (r_dbg_fetch_stall), .dbg_mem_stall (r_dbg_mem_stall),
      .dbg_lsq_busy (r_dbg_lsq_busy), .dbg_retire (r_dbg_retire),
      .dbg_rx_valid (r_dbg_rx_valid), .dbg_spi_active (r_dbg_spi_active)
  );

  // ---- c_ : cached FLASH_RAM (256B/2-way/8B, WRITEALLOCATE, subword) --------
  soc_top #(
      .MEM_CONFIG          ("FLASH_RAM"),
      .ENABLE_SUBWORD      (1),
      .PREFETCH_DEPTH      (2),
      .LSQ_DEPTH           (2),
      .ICACHE_SIZE         (256),
      .DCACHE_SIZE         (256),
      .CACHE_WAYS          (2),
      .CACHE_BLOCK         (8),
      .DCACHE_WRITE_POLICY ("WRITEALLOCATE")
  ) dut_c (
      .clk (clk), .rst_n (rst_n),
      .sck (c_sck), .mosi (c_mosi), .miso (c_miso), .cs0_n (c_cs0_n), .cs1_n (c_cs1_n),
      .uart_tx (c_uart_tx), .uart_rx (c_uart_tx),
      .scl_i (c_scl_i), .sda_i (c_sda_i), .scl_oe (c_scl_oe), .sda_oe (c_sda_oe),
      .halted (c_halted),
      .dbg_fetch_stall (c_dbg_fetch_stall), .dbg_mem_stall (c_dbg_mem_stall),
      .dbg_lsq_busy (c_dbg_lsq_busy), .dbg_retire (c_dbg_retire),
      .dbg_rx_valid (c_dbg_rx_valid), .dbg_spi_active (c_dbg_spi_active)
  );

  // ---- s_ : subword disabled (FLASH_RAM, ENABLE_SUBWORD=0) ------------------
  soc_top #(
      .MEM_CONFIG     ("FLASH_RAM"),
      .ENABLE_SUBWORD (0),
      .PREFETCH_DEPTH (2),
      .LSQ_DEPTH      (2)
  ) dut_s (
      .clk (clk), .rst_n (rst_n),
      .sck (s_sck), .mosi (s_mosi), .miso (s_miso), .cs0_n (s_cs0_n), .cs1_n (s_cs1_n),
      .uart_tx (s_uart_tx), .uart_rx (s_uart_tx),
      .scl_i (s_scl_i), .sda_i (s_sda_i), .scl_oe (s_scl_oe), .sda_oe (s_sda_oe),
      .halted (s_halted),
      .dbg_fetch_stall (s_dbg_fetch_stall), .dbg_mem_stall (s_dbg_mem_stall),
      .dbg_lsq_busy (s_dbg_lsq_busy), .dbg_retire (s_dbg_retire),
      .dbg_rx_valid (s_dbg_rx_valid), .dbg_spi_active (s_dbg_spi_active)
  );

endmodule

`default_nettype wire
