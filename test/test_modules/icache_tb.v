`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the read-only optional instruction cache
   (docs/microarchitecture/icache.md, refines docs/architecture.md §5.4). Four
   DUTs are built in one simulation so a single run covers the geometries the
   verification plan calls out (docs/verification/icache.md):

     dm_  : 32B / 1-way / 4B  — direct-mapped, single-word fill, conflicts
     l4_  : 32B / 2-way / 4B  — 2-way LRU, single-word fill
     l8_  : 64B / 2-way / 8B  — 2-word atomic fill, word-select, LRU
     bp_  : bypass (ICACHE_SIZE = 0) — pure pass-through

   The Python harness in test_icache.py binds to one DUT's signal prefix and
   plays *both* neighbours: the upstream master (drives req_* and abort like the
   prefetch unit) and the downstream §5.1 slave (drives i_req_ready and i_rsp_*,
   models SPI memory, and logs i_req_addr and i_req_atomic). */
module icache_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/icache_tb.vcd");
    $dumpvars(0, icache_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- dm_ : 32B / 1-way / 4B --------------------------------------------
  reg         dm_req_valid;
  wire        dm_req_ready;
  reg  [31:0] dm_req_addr;
  reg         dm_req_we;
  reg  [1:0]  dm_req_size;
  reg  [31:0] dm_req_wdata;
  wire        dm_rsp_valid;
  wire [31:0] dm_rsp_rdata;
  reg         dm_abort;
  wire        dm_i_req_valid;
  reg         dm_i_req_ready;
  wire [31:0] dm_i_req_addr;
  wire        dm_i_req_we;
  wire [1:0]  dm_i_req_size;
  wire [31:0] dm_i_req_wdata;
  reg         dm_i_rsp_valid;
  reg  [31:0] dm_i_rsp_rdata;
  wire        dm_i_req_atomic;
  wire        dm_i_abort;

  icache #(.ICACHE_SIZE(32), .CACHE_WAYS(1), .CACHE_BLOCK(4), .ICACHE_MEM_TECH(0)) dut_dm (
      .clk(clk), .rst_n(rst_n),
      .req_valid(dm_req_valid), .req_ready(dm_req_ready), .req_addr(dm_req_addr),
      .req_we(dm_req_we), .req_size(dm_req_size), .req_wdata(dm_req_wdata),
      .rsp_valid(dm_rsp_valid), .rsp_rdata(dm_rsp_rdata), .abort(dm_abort),
      .i_req_valid(dm_i_req_valid), .i_req_ready(dm_i_req_ready), .i_req_addr(dm_i_req_addr),
      .i_req_we(dm_i_req_we), .i_req_size(dm_i_req_size), .i_req_wdata(dm_i_req_wdata),
      .i_rsp_valid(dm_i_rsp_valid), .i_rsp_rdata(dm_i_rsp_rdata),
      .i_req_atomic(dm_i_req_atomic), .i_abort(dm_i_abort)
  );

  // ---- l4_ : 32B / 2-way / 4B --------------------------------------------
  reg         l4_req_valid;
  wire        l4_req_ready;
  reg  [31:0] l4_req_addr;
  reg         l4_req_we;
  reg  [1:0]  l4_req_size;
  reg  [31:0] l4_req_wdata;
  wire        l4_rsp_valid;
  wire [31:0] l4_rsp_rdata;
  reg         l4_abort;
  wire        l4_i_req_valid;
  reg         l4_i_req_ready;
  wire [31:0] l4_i_req_addr;
  wire        l4_i_req_we;
  wire [1:0]  l4_i_req_size;
  wire [31:0] l4_i_req_wdata;
  reg         l4_i_rsp_valid;
  reg  [31:0] l4_i_rsp_rdata;
  wire        l4_i_req_atomic;
  wire        l4_i_abort;

  icache #(.ICACHE_SIZE(32), .CACHE_WAYS(2), .CACHE_BLOCK(4), .ICACHE_MEM_TECH(0)) dut_l4 (
      .clk(clk), .rst_n(rst_n),
      .req_valid(l4_req_valid), .req_ready(l4_req_ready), .req_addr(l4_req_addr),
      .req_we(l4_req_we), .req_size(l4_req_size), .req_wdata(l4_req_wdata),
      .rsp_valid(l4_rsp_valid), .rsp_rdata(l4_rsp_rdata), .abort(l4_abort),
      .i_req_valid(l4_i_req_valid), .i_req_ready(l4_i_req_ready), .i_req_addr(l4_i_req_addr),
      .i_req_we(l4_i_req_we), .i_req_size(l4_i_req_size), .i_req_wdata(l4_i_req_wdata),
      .i_rsp_valid(l4_i_rsp_valid), .i_rsp_rdata(l4_i_rsp_rdata),
      .i_req_atomic(l4_i_req_atomic), .i_abort(l4_i_abort)
  );

  // ---- l8_ : 64B / 2-way / 8B --------------------------------------------
  reg         l8_req_valid;
  wire        l8_req_ready;
  reg  [31:0] l8_req_addr;
  reg         l8_req_we;
  reg  [1:0]  l8_req_size;
  reg  [31:0] l8_req_wdata;
  wire        l8_rsp_valid;
  wire [31:0] l8_rsp_rdata;
  reg         l8_abort;
  wire        l8_i_req_valid;
  reg         l8_i_req_ready;
  wire [31:0] l8_i_req_addr;
  wire        l8_i_req_we;
  wire [1:0]  l8_i_req_size;
  wire [31:0] l8_i_req_wdata;
  reg         l8_i_rsp_valid;
  reg  [31:0] l8_i_rsp_rdata;
  wire        l8_i_req_atomic;
  wire        l8_i_abort;

  icache #(.ICACHE_SIZE(64), .CACHE_WAYS(2), .CACHE_BLOCK(8), .ICACHE_MEM_TECH(0)) dut_l8 (
      .clk(clk), .rst_n(rst_n),
      .req_valid(l8_req_valid), .req_ready(l8_req_ready), .req_addr(l8_req_addr),
      .req_we(l8_req_we), .req_size(l8_req_size), .req_wdata(l8_req_wdata),
      .rsp_valid(l8_rsp_valid), .rsp_rdata(l8_rsp_rdata), .abort(l8_abort),
      .i_req_valid(l8_i_req_valid), .i_req_ready(l8_i_req_ready), .i_req_addr(l8_i_req_addr),
      .i_req_we(l8_i_req_we), .i_req_size(l8_i_req_size), .i_req_wdata(l8_i_req_wdata),
      .i_rsp_valid(l8_i_rsp_valid), .i_rsp_rdata(l8_i_rsp_rdata),
      .i_req_atomic(l8_i_req_atomic), .i_abort(l8_i_abort)
  );

  // ---- bp_ : bypass (ICACHE_SIZE = 0) ------------------------------------
  reg         bp_req_valid;
  wire        bp_req_ready;
  reg  [31:0] bp_req_addr;
  reg         bp_req_we;
  reg  [1:0]  bp_req_size;
  reg  [31:0] bp_req_wdata;
  wire        bp_rsp_valid;
  wire [31:0] bp_rsp_rdata;
  reg         bp_abort;
  wire        bp_i_req_valid;
  reg         bp_i_req_ready;
  wire [31:0] bp_i_req_addr;
  wire        bp_i_req_we;
  wire [1:0]  bp_i_req_size;
  wire [31:0] bp_i_req_wdata;
  reg         bp_i_rsp_valid;
  reg  [31:0] bp_i_rsp_rdata;
  wire        bp_i_req_atomic;
  wire        bp_i_abort;

  icache #(.ICACHE_SIZE(0)) dut_bp (
      .clk(clk), .rst_n(rst_n),
      .req_valid(bp_req_valid), .req_ready(bp_req_ready), .req_addr(bp_req_addr),
      .req_we(bp_req_we), .req_size(bp_req_size), .req_wdata(bp_req_wdata),
      .rsp_valid(bp_rsp_valid), .rsp_rdata(bp_rsp_rdata), .abort(bp_abort),
      .i_req_valid(bp_i_req_valid), .i_req_ready(bp_i_req_ready), .i_req_addr(bp_i_req_addr),
      .i_req_we(bp_i_req_we), .i_req_size(bp_i_req_size), .i_req_wdata(bp_i_req_wdata),
      .i_rsp_valid(bp_i_rsp_valid), .i_rsp_rdata(bp_i_rsp_rdata),
      .i_req_atomic(bp_i_req_atomic), .i_abort(bp_i_abort)
  );

endmodule
