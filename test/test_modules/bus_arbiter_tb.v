`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the 2:1 fixed-priority SPI bus arbiter. Only the arbiter is
   instantiated; both masters (instruction + data) and the downstream
   single-outstanding slave are modelled in test_bus_arbiter.py, which gives the
   tests full cycle-level control of req_ready / rsp_valid timing. */
module bus_arbiter_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/bus_arbiter_tb.vcd");
    $dumpvars(0, bus_arbiter_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- Instruction master (Python-driven) ---------------------------------
  reg         i_req_valid;
  wire        i_req_ready;
  reg  [31:0] i_req_addr;
  reg         i_req_we;
  reg  [1:0]  i_req_size;
  reg  [31:0] i_req_wdata;
  wire        i_rsp_valid;
  wire [31:0] i_rsp_rdata;
  reg         i_req_atomic;
  reg         i_abort;

  // ---- Data master (Python-driven) ----------------------------------------
  reg         d_req_valid;
  wire        d_req_ready;
  reg  [31:0] d_req_addr;
  reg         d_req_we;
  reg  [1:0]  d_req_size;
  reg  [31:0] d_req_wdata;
  wire        d_rsp_valid;
  wire [31:0] d_rsp_rdata;
  reg         d_req_atomic;
  reg         d_abort;

  // ---- Downstream slave port (Python-modelled) ----------------------------
  wire        req_valid;
  reg         req_ready;
  wire [31:0] req_addr;
  wire        req_we;
  wire [1:0]  req_size;
  wire [31:0] req_wdata;
  reg         rsp_valid;
  reg  [31:0] rsp_rdata;
  wire        burst_abort;

  bus_arbiter dut (
      .clk          (clk),
      .rst_n        (rst_n),

      .i_req_valid  (i_req_valid),
      .i_req_ready  (i_req_ready),
      .i_req_addr   (i_req_addr),
      .i_req_we     (i_req_we),
      .i_req_size   (i_req_size),
      .i_req_wdata  (i_req_wdata),
      .i_rsp_valid  (i_rsp_valid),
      .i_rsp_rdata  (i_rsp_rdata),
      .i_req_atomic (i_req_atomic),
      .i_abort      (i_abort),

      .d_req_valid  (d_req_valid),
      .d_req_ready  (d_req_ready),
      .d_req_addr   (d_req_addr),
      .d_req_we     (d_req_we),
      .d_req_size   (d_req_size),
      .d_req_wdata  (d_req_wdata),
      .d_rsp_valid  (d_rsp_valid),
      .d_rsp_rdata  (d_rsp_rdata),
      .d_req_atomic (d_req_atomic),
      .d_abort      (d_abort),

      .req_valid    (req_valid),
      .req_ready    (req_ready),
      .req_addr     (req_addr),
      .req_we       (req_we),
      .req_size     (req_size),
      .req_wdata    (req_wdata),
      .rsp_valid    (rsp_valid),
      .rsp_rdata    (rsp_rdata),
      .burst_abort  (burst_abort)
  );

endmodule
