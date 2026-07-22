`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the sequential prefetch unit (docs/microarchitecture/prefetch.md,
   refines docs/architecture.md §4.4). Four DUTs are instantiated in one build so
   a single simulation exercises every PREFETCH_DEPTH: dut_d0 (0 -> CAP 1),
   dut_d2, dut_d4, dut_d8. Each has its own core-facing and §5.1 bus ports; the
   Python Prefetch harness in test_prefetch.py binds to one DUT's signal prefix
   (p0_/p2_/p4_/p8_) and plays both neighbors — the core (drives instr_ready,
   redirect, halt) and a single-outstanding bus slave (req_ready, rsp_*). */
module prefetch_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/prefetch_tb.vcd");
    $dumpvars(0, prefetch_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- depth 0 (CAP 1) DUT -------------------------------------------------
  reg         p0_instr_ready;
  reg         p0_redirect_valid;
  reg  [31:0] p0_redirect_pc;
  reg         p0_halt;
  wire        p0_instr_valid;
  wire [31:0] p0_instr;
  wire [31:0] p0_instr_pc;
  wire        p0_req_valid;
  reg         p0_req_ready;
  wire [31:0] p0_req_addr;
  wire        p0_req_we;
  wire [1:0]  p0_req_size;
  wire [31:0] p0_req_wdata;
  reg         p0_rsp_valid;
  reg  [31:0] p0_rsp_rdata;
  wire        p0_abort;

  prefetch #(.PREFETCH_DEPTH(0)) dut_d0 (
      .clk            (clk),
      .rst_n          (rst_n),
      .instr_valid    (p0_instr_valid),
      .instr          (p0_instr),
      .instr_pc       (p0_instr_pc),
      .instr_ready    (p0_instr_ready),
      .redirect_valid (p0_redirect_valid),
      .redirect_pc    (p0_redirect_pc),
      .halt           (p0_halt),
      .req_valid      (p0_req_valid),
      .req_ready      (p0_req_ready),
      .req_addr       (p0_req_addr),
      .req_we         (p0_req_we),
      .req_size       (p0_req_size),
      .req_wdata      (p0_req_wdata),
      .rsp_valid      (p0_rsp_valid),
      .rsp_rdata      (p0_rsp_rdata),
      .abort          (p0_abort)
  );

  // ---- depth 2 DUT ---------------------------------------------------------
  reg         p2_instr_ready;
  reg         p2_redirect_valid;
  reg  [31:0] p2_redirect_pc;
  reg         p2_halt;
  wire        p2_instr_valid;
  wire [31:0] p2_instr;
  wire [31:0] p2_instr_pc;
  wire        p2_req_valid;
  reg         p2_req_ready;
  wire [31:0] p2_req_addr;
  wire        p2_req_we;
  wire [1:0]  p2_req_size;
  wire [31:0] p2_req_wdata;
  reg         p2_rsp_valid;
  reg  [31:0] p2_rsp_rdata;
  wire        p2_abort;

  prefetch #(.PREFETCH_DEPTH(2)) dut_d2 (
      .clk            (clk),
      .rst_n          (rst_n),
      .instr_valid    (p2_instr_valid),
      .instr          (p2_instr),
      .instr_pc       (p2_instr_pc),
      .instr_ready    (p2_instr_ready),
      .redirect_valid (p2_redirect_valid),
      .redirect_pc    (p2_redirect_pc),
      .halt           (p2_halt),
      .req_valid      (p2_req_valid),
      .req_ready      (p2_req_ready),
      .req_addr       (p2_req_addr),
      .req_we         (p2_req_we),
      .req_size       (p2_req_size),
      .req_wdata      (p2_req_wdata),
      .rsp_valid      (p2_rsp_valid),
      .rsp_rdata      (p2_rsp_rdata),
      .abort          (p2_abort)
  );

  // ---- depth 4 DUT ---------------------------------------------------------
  reg         p4_instr_ready;
  reg         p4_redirect_valid;
  reg  [31:0] p4_redirect_pc;
  reg         p4_halt;
  wire        p4_instr_valid;
  wire [31:0] p4_instr;
  wire [31:0] p4_instr_pc;
  wire        p4_req_valid;
  reg         p4_req_ready;
  wire [31:0] p4_req_addr;
  wire        p4_req_we;
  wire [1:0]  p4_req_size;
  wire [31:0] p4_req_wdata;
  reg         p4_rsp_valid;
  reg  [31:0] p4_rsp_rdata;
  wire        p4_abort;

  prefetch #(.PREFETCH_DEPTH(4)) dut_d4 (
      .clk            (clk),
      .rst_n          (rst_n),
      .instr_valid    (p4_instr_valid),
      .instr          (p4_instr),
      .instr_pc       (p4_instr_pc),
      .instr_ready    (p4_instr_ready),
      .redirect_valid (p4_redirect_valid),
      .redirect_pc    (p4_redirect_pc),
      .halt           (p4_halt),
      .req_valid      (p4_req_valid),
      .req_ready      (p4_req_ready),
      .req_addr       (p4_req_addr),
      .req_we         (p4_req_we),
      .req_size       (p4_req_size),
      .req_wdata      (p4_req_wdata),
      .rsp_valid      (p4_rsp_valid),
      .rsp_rdata      (p4_rsp_rdata),
      .abort          (p4_abort)
  );

  // ---- depth 8 DUT ---------------------------------------------------------
  reg         p8_instr_ready;
  reg         p8_redirect_valid;
  reg  [31:0] p8_redirect_pc;
  reg         p8_halt;
  wire        p8_instr_valid;
  wire [31:0] p8_instr;
  wire [31:0] p8_instr_pc;
  wire        p8_req_valid;
  reg         p8_req_ready;
  wire [31:0] p8_req_addr;
  wire        p8_req_we;
  wire [1:0]  p8_req_size;
  wire [31:0] p8_req_wdata;
  reg         p8_rsp_valid;
  reg  [31:0] p8_rsp_rdata;
  wire        p8_abort;

  prefetch #(.PREFETCH_DEPTH(8)) dut_d8 (
      .clk            (clk),
      .rst_n          (rst_n),
      .instr_valid    (p8_instr_valid),
      .instr          (p8_instr),
      .instr_pc       (p8_instr_pc),
      .instr_ready    (p8_instr_ready),
      .redirect_valid (p8_redirect_valid),
      .redirect_pc    (p8_redirect_pc),
      .halt           (p8_halt),
      .req_valid      (p8_req_valid),
      .req_ready      (p8_req_ready),
      .req_addr       (p8_req_addr),
      .req_we         (p8_req_we),
      .req_size       (p8_req_size),
      .req_wdata      (p8_req_wdata),
      .rsp_valid      (p8_rsp_valid),
      .rsp_rdata      (p8_rsp_rdata),
      .abort          (p8_abort)
  );

endmodule
