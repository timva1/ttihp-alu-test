`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the load/store queue (docs/microarchitecture/lsq.md, refines
   docs/architecture.md §4.5). Four DUTs are instantiated in one build so a single
   simulation exercises the parameter space; each is reachable by its signal
   prefix, and the Python LSQ harness in test_lsq.py binds to one at a time and
   plays both neighbours — the LSU/core (enqueue port + halt) and a single-
   outstanding §5.1 bus slave (d_* port):

     d2f1_ / dut_d2f1 : LSQ_DEPTH=2, LSQ_FORWARD=1  (baseline)
     d8f1_ / dut_d8f1 : LSQ_DEPTH=8, LSQ_FORWARD=1  (deep queue)
     d2f0_ / dut_d2f0 : LSQ_DEPTH=2, LSQ_FORWARD=0  (forwarding disabled)
     d0_   / dut_d0   : LSQ_DEPTH=0, LSQ_FORWARD=1  (blocking pass-through)

   The depth>0 DUTs' internal `count` is tapped out as a tb-level wire (hierarchical
   reference into the g_queue generate block) purely for occupancy / FIFO-full
   assertions — the module interface is untouched. */
module lsq_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/lsq_tb.vcd");
    $dumpvars(0, lsq_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- depth 2, forward on -------------------------------------------------
  reg         d2f1_enq_valid;
  reg         d2f1_enq_we;
  reg  [1:0]  d2f1_enq_size;
  reg  [31:0] d2f1_enq_addr;
  reg  [31:0] d2f1_enq_wdata;
  wire        d2f1_enq_ready;
  wire        d2f1_load_resp_valid;
  wire [31:0] d2f1_load_resp_rdata;
  reg         d2f1_halt;
  wire        d2f1_lsq_busy;
  wire        d2f1_load_pending;
  wire        d2f1_drained;
  wire        d2f1_d_req_valid;
  reg         d2f1_d_req_ready;
  wire [31:0] d2f1_d_req_addr;
  wire        d2f1_d_req_we;
  wire [1:0]  d2f1_d_req_size;
  wire [31:0] d2f1_d_req_wdata;
  wire        d2f1_d_req_atomic;
  wire        d2f1_d_abort;
  reg         d2f1_d_rsp_valid;
  reg  [31:0] d2f1_d_rsp_rdata;

  lsq #(.LSQ_DEPTH(2), .LSQ_FORWARD(1)) dut_d2f1 (
      .clk(clk), .rst_n(rst_n),
      .enq_valid(d2f1_enq_valid), .enq_we(d2f1_enq_we), .enq_size(d2f1_enq_size),
      .enq_addr(d2f1_enq_addr), .enq_wdata(d2f1_enq_wdata), .enq_ready(d2f1_enq_ready),
      .load_resp_valid(d2f1_load_resp_valid), .load_resp_rdata(d2f1_load_resp_rdata),
      .halt(d2f1_halt), .lsq_busy(d2f1_lsq_busy), .load_pending(d2f1_load_pending),
      .drained(d2f1_drained),
      .d_req_valid(d2f1_d_req_valid), .d_req_ready(d2f1_d_req_ready), .d_req_addr(d2f1_d_req_addr),
      .d_req_we(d2f1_d_req_we), .d_req_size(d2f1_d_req_size), .d_req_wdata(d2f1_d_req_wdata),
      .d_req_atomic(d2f1_d_req_atomic), .d_abort(d2f1_d_abort),
      .d_rsp_valid(d2f1_d_rsp_valid), .d_rsp_rdata(d2f1_d_rsp_rdata)
  );
  wire [31:0] d2f1_count = dut_d2f1.g_queue.count;

  // ---- depth 8, forward on -------------------------------------------------
  reg         d8f1_enq_valid;
  reg         d8f1_enq_we;
  reg  [1:0]  d8f1_enq_size;
  reg  [31:0] d8f1_enq_addr;
  reg  [31:0] d8f1_enq_wdata;
  wire        d8f1_enq_ready;
  wire        d8f1_load_resp_valid;
  wire [31:0] d8f1_load_resp_rdata;
  reg         d8f1_halt;
  wire        d8f1_lsq_busy;
  wire        d8f1_load_pending;
  wire        d8f1_drained;
  wire        d8f1_d_req_valid;
  reg         d8f1_d_req_ready;
  wire [31:0] d8f1_d_req_addr;
  wire        d8f1_d_req_we;
  wire [1:0]  d8f1_d_req_size;
  wire [31:0] d8f1_d_req_wdata;
  wire        d8f1_d_req_atomic;
  wire        d8f1_d_abort;
  reg         d8f1_d_rsp_valid;
  reg  [31:0] d8f1_d_rsp_rdata;

  lsq #(.LSQ_DEPTH(8), .LSQ_FORWARD(1)) dut_d8f1 (
      .clk(clk), .rst_n(rst_n),
      .enq_valid(d8f1_enq_valid), .enq_we(d8f1_enq_we), .enq_size(d8f1_enq_size),
      .enq_addr(d8f1_enq_addr), .enq_wdata(d8f1_enq_wdata), .enq_ready(d8f1_enq_ready),
      .load_resp_valid(d8f1_load_resp_valid), .load_resp_rdata(d8f1_load_resp_rdata),
      .halt(d8f1_halt), .lsq_busy(d8f1_lsq_busy), .load_pending(d8f1_load_pending),
      .drained(d8f1_drained),
      .d_req_valid(d8f1_d_req_valid), .d_req_ready(d8f1_d_req_ready), .d_req_addr(d8f1_d_req_addr),
      .d_req_we(d8f1_d_req_we), .d_req_size(d8f1_d_req_size), .d_req_wdata(d8f1_d_req_wdata),
      .d_req_atomic(d8f1_d_req_atomic), .d_abort(d8f1_d_abort),
      .d_rsp_valid(d8f1_d_rsp_valid), .d_rsp_rdata(d8f1_d_rsp_rdata)
  );
  wire [31:0] d8f1_count = dut_d8f1.g_queue.count;

  // ---- depth 2, forward off ------------------------------------------------
  reg         d2f0_enq_valid;
  reg         d2f0_enq_we;
  reg  [1:0]  d2f0_enq_size;
  reg  [31:0] d2f0_enq_addr;
  reg  [31:0] d2f0_enq_wdata;
  wire        d2f0_enq_ready;
  wire        d2f0_load_resp_valid;
  wire [31:0] d2f0_load_resp_rdata;
  reg         d2f0_halt;
  wire        d2f0_lsq_busy;
  wire        d2f0_load_pending;
  wire        d2f0_drained;
  wire        d2f0_d_req_valid;
  reg         d2f0_d_req_ready;
  wire [31:0] d2f0_d_req_addr;
  wire        d2f0_d_req_we;
  wire [1:0]  d2f0_d_req_size;
  wire [31:0] d2f0_d_req_wdata;
  wire        d2f0_d_req_atomic;
  wire        d2f0_d_abort;
  reg         d2f0_d_rsp_valid;
  reg  [31:0] d2f0_d_rsp_rdata;

  lsq #(.LSQ_DEPTH(2), .LSQ_FORWARD(0)) dut_d2f0 (
      .clk(clk), .rst_n(rst_n),
      .enq_valid(d2f0_enq_valid), .enq_we(d2f0_enq_we), .enq_size(d2f0_enq_size),
      .enq_addr(d2f0_enq_addr), .enq_wdata(d2f0_enq_wdata), .enq_ready(d2f0_enq_ready),
      .load_resp_valid(d2f0_load_resp_valid), .load_resp_rdata(d2f0_load_resp_rdata),
      .halt(d2f0_halt), .lsq_busy(d2f0_lsq_busy), .load_pending(d2f0_load_pending),
      .drained(d2f0_drained),
      .d_req_valid(d2f0_d_req_valid), .d_req_ready(d2f0_d_req_ready), .d_req_addr(d2f0_d_req_addr),
      .d_req_we(d2f0_d_req_we), .d_req_size(d2f0_d_req_size), .d_req_wdata(d2f0_d_req_wdata),
      .d_req_atomic(d2f0_d_req_atomic), .d_abort(d2f0_d_abort),
      .d_rsp_valid(d2f0_d_rsp_valid), .d_rsp_rdata(d2f0_d_rsp_rdata)
  );
  wire [31:0] d2f0_count = dut_d2f0.g_queue.count;

  // ---- depth 0, blocking pass-through --------------------------------------
  reg         d0_enq_valid;
  reg         d0_enq_we;
  reg  [1:0]  d0_enq_size;
  reg  [31:0] d0_enq_addr;
  reg  [31:0] d0_enq_wdata;
  wire        d0_enq_ready;
  wire        d0_load_resp_valid;
  wire [31:0] d0_load_resp_rdata;
  reg         d0_halt;
  wire        d0_lsq_busy;
  wire        d0_load_pending;
  wire        d0_drained;
  wire        d0_d_req_valid;
  reg         d0_d_req_ready;
  wire [31:0] d0_d_req_addr;
  wire        d0_d_req_we;
  wire [1:0]  d0_d_req_size;
  wire [31:0] d0_d_req_wdata;
  wire        d0_d_req_atomic;
  wire        d0_d_abort;
  reg         d0_d_rsp_valid;
  reg  [31:0] d0_d_rsp_rdata;

  lsq #(.LSQ_DEPTH(0), .LSQ_FORWARD(1)) dut_d0 (
      .clk(clk), .rst_n(rst_n),
      .enq_valid(d0_enq_valid), .enq_we(d0_enq_we), .enq_size(d0_enq_size),
      .enq_addr(d0_enq_addr), .enq_wdata(d0_enq_wdata), .enq_ready(d0_enq_ready),
      .load_resp_valid(d0_load_resp_valid), .load_resp_rdata(d0_load_resp_rdata),
      .halt(d0_halt), .lsq_busy(d0_lsq_busy), .load_pending(d0_load_pending),
      .drained(d0_drained),
      .d_req_valid(d0_d_req_valid), .d_req_ready(d0_d_req_ready), .d_req_addr(d0_d_req_addr),
      .d_req_we(d0_d_req_we), .d_req_size(d0_d_req_size), .d_req_wdata(d0_d_req_wdata),
      .d_req_atomic(d0_d_req_atomic), .d_abort(d0_d_abort),
      .d_rsp_valid(d0_d_rsp_valid), .d_rsp_rdata(d0_d_rsp_rdata)
  );

endmodule
