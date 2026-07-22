`default_nettype none
`timescale 1ns / 1ps

/* Testbench for the combinational load/store unit.
   One shared input bus feeds three parameter configurations so both parameter
   axes (MEM_CONFIG, ENABLE_SUBWORD) are exercised in a single run:
     - frs : FLASH_RAM, ENABLE_SUBWORD=1  (baseline; code-region store faults)
     - rrs : RAM_ONLY,  ENABLE_SUBWORD=1  (code-region store legal)
     - frw : FLASH_RAM, ENABLE_SUBWORD=0  (load extender removed)
   The cocotb test drives the shared inputs and checks each instance against a
   Python golden model (docs/verification/lsu.md). */
module lsu_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/lsu_tb.vcd");
    $dumpvars(0, lsu_tb);
    #1;
  end

  // ---- Shared inputs ----
  reg         mem_en;
  reg         mem_write;
  reg  [1:0]  mem_size;
  reg         mem_unsigned;
  reg  [31:0] addr;
  reg  [31:0] wdata;
  reg         enq_ready;
  reg         load_resp_valid;
  reg  [31:0] load_resp_rdata;

  // ---- Per-instance outputs. Suffix _frs / _rrs / _frw. ----
  wire        mem_misaligned_frs, mem_region_fault_frs, mem_accept_frs, load_valid_frs;
  wire [31:0] load_result_frs;
  wire        enq_valid_frs, enq_we_frs;
  wire [1:0]  enq_size_frs;
  wire [31:0] enq_addr_frs, enq_wdata_frs;

  wire        mem_misaligned_rrs, mem_region_fault_rrs, mem_accept_rrs, load_valid_rrs;
  wire [31:0] load_result_rrs;
  wire        enq_valid_rrs, enq_we_rrs;
  wire [1:0]  enq_size_rrs;
  wire [31:0] enq_addr_rrs, enq_wdata_rrs;

  wire        mem_misaligned_frw, mem_region_fault_frw, mem_accept_frw, load_valid_frw;
  wire [31:0] load_result_frw;
  wire        enq_valid_frw, enq_we_frw;
  wire [1:0]  enq_size_frw;
  wire [31:0] enq_addr_frw, enq_wdata_frw;

  lsu #(.ENABLE_SUBWORD(1), .MEM_CONFIG("FLASH_RAM")) frs (
      .mem_en(mem_en), .mem_write(mem_write), .mem_size(mem_size),
      .mem_unsigned(mem_unsigned), .addr(addr), .wdata(wdata),
      .mem_misaligned(mem_misaligned_frs), .mem_region_fault(mem_region_fault_frs),
      .mem_accept(mem_accept_frs), .load_valid(load_valid_frs),
      .load_result(load_result_frs),
      .enq_valid(enq_valid_frs), .enq_ready(enq_ready), .enq_we(enq_we_frs),
      .enq_size(enq_size_frs), .enq_addr(enq_addr_frs), .enq_wdata(enq_wdata_frs),
      .load_resp_valid(load_resp_valid), .load_resp_rdata(load_resp_rdata)
  );

  lsu #(.ENABLE_SUBWORD(1), .MEM_CONFIG("RAM_ONLY")) rrs (
      .mem_en(mem_en), .mem_write(mem_write), .mem_size(mem_size),
      .mem_unsigned(mem_unsigned), .addr(addr), .wdata(wdata),
      .mem_misaligned(mem_misaligned_rrs), .mem_region_fault(mem_region_fault_rrs),
      .mem_accept(mem_accept_rrs), .load_valid(load_valid_rrs),
      .load_result(load_result_rrs),
      .enq_valid(enq_valid_rrs), .enq_ready(enq_ready), .enq_we(enq_we_rrs),
      .enq_size(enq_size_rrs), .enq_addr(enq_addr_rrs), .enq_wdata(enq_wdata_rrs),
      .load_resp_valid(load_resp_valid), .load_resp_rdata(load_resp_rdata)
  );

  lsu #(.ENABLE_SUBWORD(0), .MEM_CONFIG("FLASH_RAM")) frw (
      .mem_en(mem_en), .mem_write(mem_write), .mem_size(mem_size),
      .mem_unsigned(mem_unsigned), .addr(addr), .wdata(wdata),
      .mem_misaligned(mem_misaligned_frw), .mem_region_fault(mem_region_fault_frw),
      .mem_accept(mem_accept_frw), .load_valid(load_valid_frw),
      .load_result(load_result_frw),
      .enq_valid(enq_valid_frw), .enq_ready(enq_ready), .enq_we(enq_we_frw),
      .enq_size(enq_size_frw), .enq_addr(enq_addr_frw), .enq_wdata(enq_wdata_frw),
      .load_resp_valid(load_resp_valid), .load_resp_rdata(load_resp_rdata)
  );

endmodule
