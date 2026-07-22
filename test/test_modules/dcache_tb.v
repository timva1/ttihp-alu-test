`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the write-through optional data cache
   (docs/microarchitecture/dcache.md, refines docs/architecture.md §5.4). Four
   DUTs are built in one simulation so a single run covers the geometries and
   policies the verification plan calls out (docs/verification/dcache.md):

     wt_  : 32B / 1-way / 4B, WRITETHROUGH  — DM, no-write-allocate, sub-word
     wa_  : 32B / 1-way / 4B, WRITEALLOCATE — write-allocate store-miss fill+merge
     l8_  : 64B / 2-way / 8B, WRITEALLOCATE — 2-word atomic fill, LRU, block+subword
     bp_  : bypass (DCACHE_SIZE = 0)         — pure pass-through (loads + stores)

   The Python harness in test_dcache.py binds to one DUT's signal prefix and
   plays *both* neighbours: the upstream master (drives req_* / abort like the
   LSQ, loads and sub-word stores) and the downstream §5.1 slave (drives
   d_req_ready and d_rsp_*, models byte-addressable SPI memory, applies stores,
   and logs d_req_addr / d_req_we / d_req_size / d_req_wdata / d_req_atomic). */
module dcache_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/dcache_tb.vcd");
    $dumpvars(0, dcache_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ---- wt_ : 32B / 1-way / 4B, WRITETHROUGH ------------------------------
  reg         wt_req_valid;
  wire        wt_req_ready;
  reg  [31:0] wt_req_addr;
  reg         wt_req_we;
  reg  [1:0]  wt_req_size;
  reg  [31:0] wt_req_wdata;
  wire        wt_rsp_valid;
  wire [31:0] wt_rsp_rdata;
  reg         wt_abort;
  wire        wt_d_req_valid;
  reg         wt_d_req_ready;
  wire [31:0] wt_d_req_addr;
  wire        wt_d_req_we;
  wire [1:0]  wt_d_req_size;
  wire [31:0] wt_d_req_wdata;
  reg         wt_d_rsp_valid;
  reg  [31:0] wt_d_rsp_rdata;
  wire        wt_d_req_atomic;
  wire        wt_d_abort;

  dcache #(.DCACHE_SIZE(32), .CACHE_WAYS(1), .CACHE_BLOCK(4),
           .DCACHE_WRITE_POLICY("WRITETHROUGH"), .DCACHE_MEM_TECH(0)) dut_wt (
      .clk(clk), .rst_n(rst_n),
      .req_valid(wt_req_valid), .req_ready(wt_req_ready), .req_addr(wt_req_addr),
      .req_we(wt_req_we), .req_size(wt_req_size), .req_wdata(wt_req_wdata),
      .rsp_valid(wt_rsp_valid), .rsp_rdata(wt_rsp_rdata), .abort(wt_abort),
      .d_req_valid(wt_d_req_valid), .d_req_ready(wt_d_req_ready), .d_req_addr(wt_d_req_addr),
      .d_req_we(wt_d_req_we), .d_req_size(wt_d_req_size), .d_req_wdata(wt_d_req_wdata),
      .d_rsp_valid(wt_d_rsp_valid), .d_rsp_rdata(wt_d_rsp_rdata),
      .d_req_atomic(wt_d_req_atomic), .d_abort(wt_d_abort)
  );

  // ---- wa_ : 32B / 1-way / 4B, WRITEALLOCATE -----------------------------
  reg         wa_req_valid;
  wire        wa_req_ready;
  reg  [31:0] wa_req_addr;
  reg         wa_req_we;
  reg  [1:0]  wa_req_size;
  reg  [31:0] wa_req_wdata;
  wire        wa_rsp_valid;
  wire [31:0] wa_rsp_rdata;
  reg         wa_abort;
  wire        wa_d_req_valid;
  reg         wa_d_req_ready;
  wire [31:0] wa_d_req_addr;
  wire        wa_d_req_we;
  wire [1:0]  wa_d_req_size;
  wire [31:0] wa_d_req_wdata;
  reg         wa_d_rsp_valid;
  reg  [31:0] wa_d_rsp_rdata;
  wire        wa_d_req_atomic;
  wire        wa_d_abort;

  dcache #(.DCACHE_SIZE(32), .CACHE_WAYS(1), .CACHE_BLOCK(4),
           .DCACHE_WRITE_POLICY("WRITEALLOCATE"), .DCACHE_MEM_TECH(0)) dut_wa (
      .clk(clk), .rst_n(rst_n),
      .req_valid(wa_req_valid), .req_ready(wa_req_ready), .req_addr(wa_req_addr),
      .req_we(wa_req_we), .req_size(wa_req_size), .req_wdata(wa_req_wdata),
      .rsp_valid(wa_rsp_valid), .rsp_rdata(wa_rsp_rdata), .abort(wa_abort),
      .d_req_valid(wa_d_req_valid), .d_req_ready(wa_d_req_ready), .d_req_addr(wa_d_req_addr),
      .d_req_we(wa_d_req_we), .d_req_size(wa_d_req_size), .d_req_wdata(wa_d_req_wdata),
      .d_rsp_valid(wa_d_rsp_valid), .d_rsp_rdata(wa_d_rsp_rdata),
      .d_req_atomic(wa_d_req_atomic), .d_abort(wa_d_abort)
  );

  // ---- l8_ : 64B / 2-way / 8B, WRITEALLOCATE -----------------------------
  reg         l8_req_valid;
  wire        l8_req_ready;
  reg  [31:0] l8_req_addr;
  reg         l8_req_we;
  reg  [1:0]  l8_req_size;
  reg  [31:0] l8_req_wdata;
  wire        l8_rsp_valid;
  wire [31:0] l8_rsp_rdata;
  reg         l8_abort;
  wire        l8_d_req_valid;
  reg         l8_d_req_ready;
  wire [31:0] l8_d_req_addr;
  wire        l8_d_req_we;
  wire [1:0]  l8_d_req_size;
  wire [31:0] l8_d_req_wdata;
  reg         l8_d_rsp_valid;
  reg  [31:0] l8_d_rsp_rdata;
  wire        l8_d_req_atomic;
  wire        l8_d_abort;

  dcache #(.DCACHE_SIZE(64), .CACHE_WAYS(2), .CACHE_BLOCK(8),
           .DCACHE_WRITE_POLICY("WRITEALLOCATE"), .DCACHE_MEM_TECH(0)) dut_l8 (
      .clk(clk), .rst_n(rst_n),
      .req_valid(l8_req_valid), .req_ready(l8_req_ready), .req_addr(l8_req_addr),
      .req_we(l8_req_we), .req_size(l8_req_size), .req_wdata(l8_req_wdata),
      .rsp_valid(l8_rsp_valid), .rsp_rdata(l8_rsp_rdata), .abort(l8_abort),
      .d_req_valid(l8_d_req_valid), .d_req_ready(l8_d_req_ready), .d_req_addr(l8_d_req_addr),
      .d_req_we(l8_d_req_we), .d_req_size(l8_d_req_size), .d_req_wdata(l8_d_req_wdata),
      .d_rsp_valid(l8_d_rsp_valid), .d_rsp_rdata(l8_d_rsp_rdata),
      .d_req_atomic(l8_d_req_atomic), .d_abort(l8_d_abort)
  );

  // ---- bp_ : bypass (DCACHE_SIZE = 0) ------------------------------------
  reg         bp_req_valid;
  wire        bp_req_ready;
  reg  [31:0] bp_req_addr;
  reg         bp_req_we;
  reg  [1:0]  bp_req_size;
  reg  [31:0] bp_req_wdata;
  wire        bp_rsp_valid;
  wire [31:0] bp_rsp_rdata;
  reg         bp_abort;
  wire        bp_d_req_valid;
  reg         bp_d_req_ready;
  wire [31:0] bp_d_req_addr;
  wire        bp_d_req_we;
  wire [1:0]  bp_d_req_size;
  wire [31:0] bp_d_req_wdata;
  reg         bp_d_rsp_valid;
  reg  [31:0] bp_d_rsp_rdata;
  wire        bp_d_req_atomic;
  wire        bp_d_abort;

  dcache #(.DCACHE_SIZE(0)) dut_bp (
      .clk(clk), .rst_n(rst_n),
      .req_valid(bp_req_valid), .req_ready(bp_req_ready), .req_addr(bp_req_addr),
      .req_we(bp_req_we), .req_size(bp_req_size), .req_wdata(bp_req_wdata),
      .rsp_valid(bp_rsp_valid), .rsp_rdata(bp_rsp_rdata), .abort(bp_abort),
      .d_req_valid(bp_d_req_valid), .d_req_ready(bp_d_req_ready), .d_req_addr(bp_d_req_addr),
      .d_req_we(bp_d_req_we), .d_req_size(bp_d_req_size), .d_req_wdata(bp_d_req_wdata),
      .d_rsp_valid(bp_d_rsp_valid), .d_rsp_rdata(bp_d_rsp_rdata),
      .d_req_atomic(bp_d_req_atomic), .d_abort(bp_d_abort)
  );

endmodule
