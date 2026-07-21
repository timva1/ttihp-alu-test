`default_nettype none
`timescale 1ns / 1ps

/* Testbench for periph_regs (peripheral register decode / bus response).

   Three instances share the Python-driven bus port:
     - dut       : default parameters; target of all behavioral tests. Its
                   uart_rdata/i2c_rdata are mock read buses driven by Python.
     - dut_area  : area-derived config, with the fields the speed preset leaves
                   at default deliberately flipped, so the two SYS_ID instances
                   together toggle every fingerprint field.
     - dut_speed : the Section 3 speed tape-out preset.
   dut_area / dut_speed are read only at offset 0x24 (SYS_ID is a constant), so
   the shared bus regs are enough to verify the fingerprint encoding across
   configs without a second make invocation.

   See test/test_periph_regs.py and docs/verification/periph_regs.md. */
module periph_regs_tb ();

  // Dump the signals to a VCD file. You can view it with gtkwave or surfer.
  initial begin
    $dumpfile("waves/periph_regs_tb.vcd");
    $dumpvars(0, periph_regs_tb);
    #1;
  end

  reg         clk;
  reg         rst_n;

  // ---- shared bus slave drive (Python) ------------------------------------
  reg         req_valid;
  reg         req_we;
  reg  [7:0]  req_addr;
  reg  [1:0]  req_size;
  reg  [31:0] req_wdata;

  // ---- mock peripheral read buses (only meaningful for dut) ----------------
  reg  [31:0] uart_rdata;
  reg  [31:0] i2c_rdata;

  // ---- dut observation -----------------------------------------------------
  wire        req_ready;
  wire        rsp_valid;
  wire [31:0] rsp_rdata;
  wire [3:0]  periph_addr;
  wire        periph_we;
  wire [31:0] periph_wdata;
  wire        uart_access;
  wire        i2c_access;
  wire [7:0]  spi_div;

  periph_regs dut (
      .clk         (clk),
      .rst_n       (rst_n),
      .req_valid   (req_valid),
      .req_we      (req_we),
      .req_addr    (req_addr),
      .req_size    (req_size),
      .req_wdata   (req_wdata),
      .req_ready   (req_ready),
      .rsp_valid   (rsp_valid),
      .rsp_rdata   (rsp_rdata),
      .periph_addr (periph_addr),
      .periph_we   (periph_we),
      .periph_wdata(periph_wdata),
      .uart_access (uart_access),
      .i2c_access  (i2c_access),
      .uart_rdata  (uart_rdata),
      .i2c_rdata   (i2c_rdata),
      .spi_div     (spi_div)
  );

  // ---- SYS_ID coverage instances ------------------------------------------
  // area-derived: flip ENABLE_SUBWORD / MEM_CONFIG / LSQ_FORWARD /
  // DCACHE_WRITEALLOC (the bits the speed preset below leaves at default) and
  // use a distinct version, so the two instances together exercise every field.
  wire        rsp_valid_area;
  wire [31:0] rsp_rdata_area;
  periph_regs #(
      .SPI_CLK_DIV_RST    (8'd4),
      .SYS_VERSION        (8'h2A),
      .CORE_ARCH_PIPE     (1'b0),   // MULTICYCLE
      .ENABLE_SUBWORD     (1'b0),
      .MEM_CONFIG_FLASHRAM(1'b0),   // RAM_ONLY
      .LSQ_FORWARD        (1'b0),
      .DCACHE_WRITEALLOC  (1'b1),   // WRITEALLOCATE
      .CACHE_2WAY         (1'b0),
      .CACHE_BLOCK8       (1'b0),
      .PREFETCH_DEPTH_ENC (2'd1),   // 2
      .LSQ_DEPTH_ENC      (2'd1),   // 2
      .ICACHE_SIZE_ENC    (3'd0),   // off
      .DCACHE_SIZE_ENC    (3'd0)    // off
  ) dut_area (
      .clk         (clk),
      .rst_n       (rst_n),
      .req_valid   (req_valid),
      .req_we      (req_we),
      .req_addr    (req_addr),
      .req_size    (req_size),
      .req_wdata   (req_wdata),
      .req_ready   (),
      .rsp_valid   (rsp_valid_area),
      .rsp_rdata   (rsp_rdata_area),
      .periph_addr (),
      .periph_we   (),
      .periph_wdata(),
      .uart_access (),
      .i2c_access  (),
      .uart_rdata  (32'b0),
      .i2c_rdata   (32'b0),
      .spi_div     ()
  );

  // speed preset (Section 3): PIPELINED, PREFETCH/LSQ depth 8, I$/D$ 256 B,
  // 2-way, 8 B block, write-through, subword on, FLASH_RAM, forwarding on.
  wire        rsp_valid_speed;
  wire [31:0] rsp_rdata_speed;
  periph_regs #(
      .SPI_CLK_DIV_RST    (8'd4),
      .SYS_VERSION        (8'd1),
      .CORE_ARCH_PIPE     (1'b1),   // PIPELINED
      .ENABLE_SUBWORD     (1'b1),
      .MEM_CONFIG_FLASHRAM(1'b1),   // FLASH_RAM
      .LSQ_FORWARD        (1'b1),
      .DCACHE_WRITEALLOC  (1'b0),   // WRITETHROUGH
      .CACHE_2WAY         (1'b1),   // 2-way
      .CACHE_BLOCK8       (1'b1),   // 8 B
      .PREFETCH_DEPTH_ENC (2'd3),   // 8
      .LSQ_DEPTH_ENC      (2'd3),   // 8
      .ICACHE_SIZE_ENC    (3'd4),   // 256
      .DCACHE_SIZE_ENC    (3'd4)    // 256
  ) dut_speed (
      .clk         (clk),
      .rst_n       (rst_n),
      .req_valid   (req_valid),
      .req_we      (req_we),
      .req_addr    (req_addr),
      .req_size    (req_size),
      .req_wdata   (req_wdata),
      .req_ready   (),
      .rsp_valid   (rsp_valid_speed),
      .rsp_rdata   (rsp_rdata_speed),
      .periph_addr (),
      .periph_we   (),
      .periph_wdata(),
      .uart_access (),
      .i2c_access  (),
      .uart_rdata  (32'b0),
      .i2c_rdata   (32'b0),
      .spi_div     ()
  );

endmodule
