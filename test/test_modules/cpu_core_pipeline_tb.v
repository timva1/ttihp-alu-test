`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the PIPELINED RV32E core (docs/microarchitecture/cpu_core.md
   "PIPELINED variant", refines docs/architecture.md §2.2/§4.1/§4.3/§4.4/§4.5).

   Identical three-DUT structure to cpu_core_tb.v but CORE_ARCH="PIPELINED", so
   test_cpu_core_pipeline.py reuses the same behavioral prefetch/LSQ models and
   the carried-over ISA/halt suite, and adds pipeline-specific hazard tests.
   Each DUT is reachable by its signal prefix; the Python harness binds one at a
   time and plays both neighbours:

     a_ / dut_a : ENABLE_SUBWORD=1, MEM_CONFIG="FLASH_RAM"  (baseline, full suite)
     b_ / dut_b : ENABLE_SUBWORD=0, MEM_CONFIG="FLASH_RAM"  (subword disabled)
     c_ / dut_c : ENABLE_SUBWORD=1, MEM_CONFIG="RAM_ONLY"   (code region writable)

   The internal register file is read hierarchically from Python
   (dut_<x>.g_pipelined.u_rf.regs[i]). Unlike cpu_core_tb.v, the retire /
   fetch_stall debug taps are wired out so the throughput tests can count
   retirements. */
module cpu_core_pipeline_tb ();

  initial begin
    $dumpfile("waves/cpu_core_pipeline_tb.vcd");
    $dumpvars(0, cpu_core_pipeline_tb);
    #1;
  end

  reg clk;
  reg rst_n;

  // ===== a_ : ENABLE_SUBWORD=1, FLASH_RAM =====================================
  reg         a_instr_valid;
  reg  [31:0] a_instr;
  reg  [31:0] a_instr_pc;
  wire        a_instr_ready;
  wire        a_redirect_valid;
  wire [31:0] a_redirect_pc;
  wire        a_halt;
  wire        a_enq_valid;
  reg         a_enq_ready;
  wire        a_enq_we;
  wire [1:0]  a_enq_size;
  wire [31:0] a_enq_addr;
  wire [31:0] a_enq_wdata;
  reg         a_load_resp_valid;
  reg  [31:0] a_load_resp_rdata;
  reg         a_lsq_empty;
  wire        a_halted;
  wire        a_retire;
  wire        a_fetch_stall;

  cpu_core #(.CORE_ARCH("PIPELINED"), .RV32E(1),
             .ENABLE_SUBWORD(1), .MEM_CONFIG("FLASH_RAM")) dut_a (
      .clk(clk), .rst_n(rst_n),
      .instr_valid(a_instr_valid), .instr(a_instr), .instr_pc(a_instr_pc),
      .instr_ready(a_instr_ready), .redirect_valid(a_redirect_valid),
      .redirect_pc(a_redirect_pc), .halt(a_halt),
      .enq_valid(a_enq_valid), .enq_ready(a_enq_ready), .enq_we(a_enq_we),
      .enq_size(a_enq_size), .enq_addr(a_enq_addr), .enq_wdata(a_enq_wdata),
      .load_resp_valid(a_load_resp_valid), .load_resp_rdata(a_load_resp_rdata),
      .lsq_empty(a_lsq_empty), .halted(a_halted),
      .retire(a_retire), .fetch_stall(a_fetch_stall)
  );

  // ===== b_ : ENABLE_SUBWORD=0, FLASH_RAM =====================================
  reg         b_instr_valid;
  reg  [31:0] b_instr;
  reg  [31:0] b_instr_pc;
  wire        b_instr_ready;
  wire        b_redirect_valid;
  wire [31:0] b_redirect_pc;
  wire        b_halt;
  wire        b_enq_valid;
  reg         b_enq_ready;
  wire        b_enq_we;
  wire [1:0]  b_enq_size;
  wire [31:0] b_enq_addr;
  wire [31:0] b_enq_wdata;
  reg         b_load_resp_valid;
  reg  [31:0] b_load_resp_rdata;
  reg         b_lsq_empty;
  wire        b_halted;
  wire        b_retire;
  wire        b_fetch_stall;

  cpu_core #(.CORE_ARCH("PIPELINED"), .RV32E(1),
             .ENABLE_SUBWORD(0), .MEM_CONFIG("FLASH_RAM")) dut_b (
      .clk(clk), .rst_n(rst_n),
      .instr_valid(b_instr_valid), .instr(b_instr), .instr_pc(b_instr_pc),
      .instr_ready(b_instr_ready), .redirect_valid(b_redirect_valid),
      .redirect_pc(b_redirect_pc), .halt(b_halt),
      .enq_valid(b_enq_valid), .enq_ready(b_enq_ready), .enq_we(b_enq_we),
      .enq_size(b_enq_size), .enq_addr(b_enq_addr), .enq_wdata(b_enq_wdata),
      .load_resp_valid(b_load_resp_valid), .load_resp_rdata(b_load_resp_rdata),
      .lsq_empty(b_lsq_empty), .halted(b_halted),
      .retire(b_retire), .fetch_stall(b_fetch_stall)
  );

  // ===== c_ : ENABLE_SUBWORD=1, RAM_ONLY ======================================
  reg         c_instr_valid;
  reg  [31:0] c_instr;
  reg  [31:0] c_instr_pc;
  wire        c_instr_ready;
  wire        c_redirect_valid;
  wire [31:0] c_redirect_pc;
  wire        c_halt;
  wire        c_enq_valid;
  reg         c_enq_ready;
  wire        c_enq_we;
  wire [1:0]  c_enq_size;
  wire [31:0] c_enq_addr;
  wire [31:0] c_enq_wdata;
  reg         c_load_resp_valid;
  reg  [31:0] c_load_resp_rdata;
  reg         c_lsq_empty;
  wire        c_halted;
  wire        c_retire;
  wire        c_fetch_stall;

  cpu_core #(.CORE_ARCH("PIPELINED"), .RV32E(1),
             .ENABLE_SUBWORD(1), .MEM_CONFIG("RAM_ONLY")) dut_c (
      .clk(clk), .rst_n(rst_n),
      .instr_valid(c_instr_valid), .instr(c_instr), .instr_pc(c_instr_pc),
      .instr_ready(c_instr_ready), .redirect_valid(c_redirect_valid),
      .redirect_pc(c_redirect_pc), .halt(c_halt),
      .enq_valid(c_enq_valid), .enq_ready(c_enq_ready), .enq_we(c_enq_we),
      .enq_size(c_enq_size), .enq_addr(c_enq_addr), .enq_wdata(c_enq_wdata),
      .load_resp_valid(c_load_resp_valid), .load_resp_rdata(c_load_resp_rdata),
      .lsq_empty(c_lsq_empty), .halted(c_halted),
      .retire(c_retire), .fetch_stall(c_fetch_stall)
  );

endmodule

`default_nettype wire
