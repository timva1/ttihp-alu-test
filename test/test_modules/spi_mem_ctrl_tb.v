`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the SPI memory controller (command layer + burst logic over an
   internal spi_phy). Two DUTs are instantiated so a single build exercises both
   MEM_CONFIG values: dut_flash ("FLASH_RAM") and dut_ram ("RAM_ONLY"). Each has
   its own internal-bus port and SPI pins; the Python SpiMemSlave model in
   test_spi_mem_ctrl.py attaches to whichever DUT a test drives. */
module spi_mem_ctrl_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/spi_mem_ctrl_tb.vcd");
    $dumpvars(0, spi_mem_ctrl_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- FLASH_RAM DUT -------------------------------------------------------
  reg         f_req_valid;
  wire        f_req_ready;
  reg  [31:0] f_req_addr;
  reg         f_req_we;
  reg  [1:0]  f_req_size;
  reg  [31:0] f_req_wdata;
  wire        f_rsp_valid;
  wire [31:0] f_rsp_rdata;
  reg         f_burst_abort;
  reg  [7:0]  f_spi_clk_div;
  wire        f_spi_active;
  wire        f_sck;
  wire        f_mosi;
  reg         f_miso;
  wire        f_cs0_n;
  wire        f_cs1_n;

  spi_mem_ctrl #(
      .MEM_CONFIG ("FLASH_RAM")
  ) dut_flash (
      .clk         (clk),
      .rst_n       (rst_n),
      .req_valid   (f_req_valid),
      .req_ready   (f_req_ready),
      .req_addr    (f_req_addr),
      .req_we      (f_req_we),
      .req_size    (f_req_size),
      .req_wdata   (f_req_wdata),
      .rsp_valid   (f_rsp_valid),
      .rsp_rdata   (f_rsp_rdata),
      .burst_abort (f_burst_abort),
      .spi_clk_div (f_spi_clk_div),
      .spi_active  (f_spi_active),
      .sck         (f_sck),
      .mosi        (f_mosi),
      .miso        (f_miso),
      .cs0_n       (f_cs0_n),
      .cs1_n       (f_cs1_n)
  );

  // ---- RAM_ONLY DUT --------------------------------------------------------
  reg         r_req_valid;
  wire        r_req_ready;
  reg  [31:0] r_req_addr;
  reg         r_req_we;
  reg  [1:0]  r_req_size;
  reg  [31:0] r_req_wdata;
  wire        r_rsp_valid;
  wire [31:0] r_rsp_rdata;
  reg         r_burst_abort;
  reg  [7:0]  r_spi_clk_div;
  wire        r_spi_active;
  wire        r_sck;
  wire        r_mosi;
  reg         r_miso;
  wire        r_cs0_n;
  wire        r_cs1_n;

  spi_mem_ctrl #(
      .MEM_CONFIG ("RAM_ONLY")
  ) dut_ram (
      .clk         (clk),
      .rst_n       (rst_n),
      .req_valid   (r_req_valid),
      .req_ready   (r_req_ready),
      .req_addr    (r_req_addr),
      .req_we      (r_req_we),
      .req_size    (r_req_size),
      .req_wdata   (r_req_wdata),
      .rsp_valid   (r_rsp_valid),
      .rsp_rdata   (r_rsp_rdata),
      .burst_abort (r_burst_abort),
      .spi_clk_div (r_spi_clk_div),
      .spi_active  (r_spi_active),
      .sck         (r_sck),
      .mosi        (r_mosi),
      .miso        (r_miso),
      .cs0_n       (r_cs0_n),
      .cs1_n       (r_cs1_n)
  );

endmodule
