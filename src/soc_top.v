// soc_top.v — SoC integration: parameters, bus wiring, address decode.
//
// Everything inside the TinyTapeout wrapper except pin mapping. project.v
// (tt_um_timva1_rv32e) instantiates exactly one soc_top with the tape-out
// parameter set and maps this boundary to TT pins (§7).
//
// Pure structure: sub-block instances, the data-port peripheral demux, the
// SYS_ID parameter encoding, the reset synchronizer, and the debug taps. No
// datapath, no FSM. The only sequential state owned here is the 2-flop reset
// synchronizer and the one-bit dbg_retire heartbeat flop (§7).
//
// Implementation grouping (differs from the §1 logical diagram): cpu_core holds
// only decoder/alu/rf/lsu; the two FIFO decouplers prefetch and lsq are
// instantiated *here*. Paths:
//   instr:  cpu_core -- prefetch -- icache -- bus_arbiter.i_
//   data:   cpu_core -- lsq -- DEMUX(addr[31:30]) -+- dcache -- bus_arbiter.d_
//                                                   \- periph_regs (peripheral)
//   memory: bus_arbiter -- spi_mem_ctrl (spi_phy inside) -- SPI pins
//
// See docs/microarchitecture/soc_top.md (refines docs/architecture.md §1, §3,
// §5.1, §6, §7, §8).

`default_nettype none

module soc_top #(
    parameter         CORE_ARCH           = "MULTICYCLE", // "MULTICYCLE" | "PIPELINED"
    parameter         OPT_GOAL            = "AREA",       // "AREA" | "SPEED"
    parameter integer ENABLE_SUBWORD      = 1,            // byte/half loads & stores
    parameter integer PREFETCH_DEPTH      = 2,            // 0, 2, 4, 8
    parameter         MEM_CONFIG          = "FLASH_RAM",  // "FLASH_RAM" | "RAM_ONLY"
    parameter [31:0]  RESET_PC            = 32'h0000_0000,
    parameter [7:0]   SPI_CLK_DIV_RST     = 8'd4,
    parameter [15:0]  UART_DIV_RST        = 16'd433,
    parameter integer LSQ_DEPTH           = 2,            // 0, 2, 4, 8
    parameter integer LSQ_FORWARD         = 1,            // store->load forwarding
    parameter integer ICACHE_SIZE         = 0,            // 0/32/64/128/256 bytes
    parameter integer DCACHE_SIZE         = 0,            // 0/32/64/128/256 bytes
    parameter         DCACHE_WRITE_POLICY = "WRITETHROUGH", // "WRITETHROUGH" | "WRITEALLOCATE"
    parameter integer CACHE_WAYS          = 1,            // 1 | 2 (both caches)
    parameter integer CACHE_BLOCK         = 4,            // 4 | 8 bytes (both caches)
    parameter integer ICACHE_MEM_TECH     = 0,            // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
    parameter integer DCACHE_MEM_TECH     = 0             // same encoding, independent
) (
    input  wire        clk,
    input  wire        rst_n,           // async active-low (synchronized internally)

    // ---- SPI memory bus (§5.2) ----
    output wire        sck,
    output wire        mosi,
    input  wire        miso,
    output wire        cs0_n,
    output wire        cs1_n,

    // ---- UART (§6.1) ----
    output wire        uart_tx,
    input  wire        uart_rx,

    // ---- I2C (§6.2), open-drain: *_oe = 1 pulls the line low ----
    input  wire        scl_i,
    input  wire        sda_i,
    output wire        scl_oe,
    output wire        sda_oe,

    // ---- Status / debug (§7) ----
    output wire        halted,
    output wire        dbg_fetch_stall,
    output wire        dbg_mem_stall,
    output wire        dbg_lsq_busy,
    output wire        dbg_retire,
    output wire        dbg_rx_valid,
    output wire        dbg_spi_active
);

    // =====================================================================
    // SYS_ID fingerprint encoding (§6): map soc_top params to the pre-encoded
    // parameters periph_regs lays into SYS_ID[23:0].
    // =====================================================================
    localparam CORE_ARCH_PIPE      = (CORE_ARCH == "PIPELINED");
    localparam MEM_CONFIG_FLASHRAM = (MEM_CONFIG == "FLASH_RAM");
    localparam DCACHE_WRITEALLOC   = (DCACHE_WRITE_POLICY == "WRITEALLOCATE");
    localparam CACHE_2WAY          = (CACHE_WAYS == 2);
    localparam CACHE_BLOCK8        = (CACHE_BLOCK == 8);

    // 0/2/4/8 -> 0..3
    localparam [1:0] PREFETCH_DEPTH_ENC =
        (PREFETCH_DEPTH == 0) ? 2'd0 :
        (PREFETCH_DEPTH == 2) ? 2'd1 :
        (PREFETCH_DEPTH == 4) ? 2'd2 : 2'd3;
    localparam [1:0] LSQ_DEPTH_ENC =
        (LSQ_DEPTH == 0) ? 2'd0 :
        (LSQ_DEPTH == 2) ? 2'd1 :
        (LSQ_DEPTH == 4) ? 2'd2 : 2'd3;
    // 0/32/64/128/256 -> 0..4
    localparam [2:0] ICACHE_SIZE_ENC =
        (ICACHE_SIZE == 0)   ? 3'd0 :
        (ICACHE_SIZE == 32)  ? 3'd1 :
        (ICACHE_SIZE == 64)  ? 3'd2 :
        (ICACHE_SIZE == 128) ? 3'd3 : 3'd4;
    localparam [2:0] DCACHE_SIZE_ENC =
        (DCACHE_SIZE == 0)   ? 3'd0 :
        (DCACHE_SIZE == 32)  ? 3'd1 :
        (DCACHE_SIZE == 64)  ? 3'd2 :
        (DCACHE_SIZE == 128) ? 3'd3 : 3'd4;

    // =====================================================================
    // Reset synchronizer (§7): async assert, synchronous deassert. rst_n_sync
    // feeds every submodule; project.v passes the raw async rst_n in here.
    // =====================================================================
    reg rst_sync_meta, rst_sync_q;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rst_sync_meta <= 1'b0;
            rst_sync_q    <= 1'b0;
        end else begin
            rst_sync_meta <= 1'b1;
            rst_sync_q    <= rst_sync_meta;
        end
    end
    wire rst_n_sync = rst_sync_q;

    // =====================================================================
    // Core <-> prefetch (instruction side) and core <-> lsq (data side).
    // =====================================================================
    wire        instr_valid, instr_ready, redirect_valid;
    wire [31:0] instr, instr_pc, redirect_pc;
    wire        core_halt;               // cpu_core.halt -> prefetch.halt, lsq.halt

    wire        enq_valid, enq_ready, enq_we;
    wire [1:0]  enq_size;
    wire [31:0] enq_addr, enq_wdata;
    wire        load_resp_valid;
    wire [31:0] load_resp_rdata;
    wire        lsq_drained;             // lsq.drained -> cpu_core.lsq_empty (§2.2)

    wire        core_retire, core_fetch_stall;

    cpu_core #(
        .CORE_ARCH      (CORE_ARCH),
        .RV32E          (1),
        .ENABLE_SUBWORD (ENABLE_SUBWORD),
        .MEM_CONFIG     (MEM_CONFIG)
    ) u_cpu_core (
        .clk             (clk),
        .rst_n           (rst_n_sync),
        // instruction side
        .instr_valid     (instr_valid),
        .instr           (instr),
        .instr_pc        (instr_pc),
        .instr_ready     (instr_ready),
        .redirect_valid  (redirect_valid),
        .redirect_pc     (redirect_pc),
        .halt            (core_halt),
        // data side
        .enq_valid       (enq_valid),
        .enq_ready       (enq_ready),
        .enq_we          (enq_we),
        .enq_size        (enq_size),
        .enq_addr        (enq_addr),
        .enq_wdata       (enq_wdata),
        .load_resp_valid (load_resp_valid),
        .load_resp_rdata (load_resp_rdata),
        .lsq_empty       (lsq_drained),
        // status / debug
        .halted          (halted),
        .retire          (core_retire),
        .fetch_stall     (core_fetch_stall)
    );

    // =====================================================================
    // Prefetch unit -> icache (instruction bus master).
    // =====================================================================
    wire        pf_req_valid, pf_req_ready, pf_req_we, pf_rsp_valid, pf_abort;
    wire [1:0]  pf_req_size;
    wire [31:0] pf_req_addr, pf_req_wdata, pf_rsp_rdata;

    prefetch #(
        .PREFETCH_DEPTH (PREFETCH_DEPTH),
        .RESET_PC       (RESET_PC)
    ) u_prefetch (
        .clk            (clk),
        .rst_n          (rst_n_sync),
        .instr_valid    (instr_valid),
        .instr          (instr),
        .instr_pc       (instr_pc),
        .instr_ready    (instr_ready),
        .redirect_valid (redirect_valid),
        .redirect_pc    (redirect_pc),
        .halt           (core_halt),
        .req_valid      (pf_req_valid),
        .req_ready      (pf_req_ready),
        .req_addr       (pf_req_addr),
        .req_we         (pf_req_we),
        .req_size       (pf_req_size),
        .req_wdata      (pf_req_wdata),
        .rsp_valid      (pf_rsp_valid),
        .rsp_rdata      (pf_rsp_rdata),
        .abort          (pf_abort)
    );

    // icache -> bus_arbiter (i_ port). Bypasses transparently at ICACHE_SIZE=0.
    wire        ic_i_req_valid, ic_i_req_ready, ic_i_req_we;
    wire [1:0]  ic_i_req_size;
    wire [31:0] ic_i_req_addr, ic_i_req_wdata;
    wire        ic_i_rsp_valid, ic_i_req_atomic, ic_i_abort;
    wire [31:0] ic_i_rsp_rdata;

    icache #(
        .ICACHE_SIZE     (ICACHE_SIZE),
        .CACHE_WAYS      (CACHE_WAYS),
        .CACHE_BLOCK     (CACHE_BLOCK),
        .ICACHE_MEM_TECH (ICACHE_MEM_TECH)
    ) u_icache (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        // upstream slave (from prefetch)
        .req_valid    (pf_req_valid),
        .req_ready    (pf_req_ready),
        .req_addr     (pf_req_addr),
        .req_we       (pf_req_we),
        .req_size     (pf_req_size),
        .req_wdata    (pf_req_wdata),
        .rsp_valid    (pf_rsp_valid),
        .rsp_rdata    (pf_rsp_rdata),
        .abort        (pf_abort),
        // downstream master (to bus_arbiter i_)
        .i_req_valid  (ic_i_req_valid),
        .i_req_ready  (ic_i_req_ready),
        .i_req_addr   (ic_i_req_addr),
        .i_req_we     (ic_i_req_we),
        .i_req_size   (ic_i_req_size),
        .i_req_wdata  (ic_i_req_wdata),
        .i_rsp_valid  (ic_i_rsp_valid),
        .i_rsp_rdata  (ic_i_rsp_rdata),
        .i_req_atomic (ic_i_req_atomic),
        .i_abort      (ic_i_abort)
    );

    // =====================================================================
    // Load/store queue (data bus master). Presents memory + peripheral on one
    // d_req_* port; soc_top demuxes on addr[31:30] below.
    // =====================================================================
    wire        lsq_busy, load_pending;
    wire        d_req_valid, d_req_ready, d_req_we, d_req_atomic, d_abort;
    wire [1:0]  d_req_size;
    wire [31:0] d_req_addr, d_req_wdata;
    wire        d_rsp_valid;
    wire [31:0] d_rsp_rdata;

    lsq #(
        .LSQ_DEPTH   (LSQ_DEPTH),
        .LSQ_FORWARD (LSQ_FORWARD)
    ) u_lsq (
        .clk             (clk),
        .rst_n           (rst_n_sync),
        // enqueue (from LSU inside cpu_core)
        .enq_valid       (enq_valid),
        .enq_we          (enq_we),
        .enq_size        (enq_size),
        .enq_addr        (enq_addr),
        .enq_wdata       (enq_wdata),
        .enq_ready       (enq_ready),
        // load response (to LSU)
        .load_resp_valid (load_resp_valid),
        .load_resp_rdata (load_resp_rdata),
        // control / status
        .halt            (core_halt),
        .lsq_busy        (lsq_busy),
        .load_pending    (load_pending),
        .drained         (lsq_drained),
        // data-master port
        .d_req_valid     (d_req_valid),
        .d_req_ready     (d_req_ready),
        .d_req_addr      (d_req_addr),
        .d_req_we        (d_req_we),
        .d_req_size      (d_req_size),
        .d_req_wdata     (d_req_wdata),
        .d_req_atomic    (d_req_atomic),   // tied 0 upstream; unused (see below)
        .d_abort         (d_abort),
        .d_rsp_valid     (d_rsp_valid),
        .d_rsp_rdata     (d_rsp_rdata)
    );

    // ---- Data-port peripheral demux (§5.1) --------------------------------
    // Reserved region (2'b11) is halted in the LSU before enqueue, so 2'b10 is
    // the only addr[31]==1 case reaching here.
    wire is_periph = (d_req_addr[31:30] == 2'b10);

    // dcache upstream slave (memory-region requests only)
    wire        dc_req_ready, dc_rsp_valid;
    wire [31:0] dc_rsp_rdata;
    // periph_regs slave
    wire        pr_req_ready, pr_rsp_valid;
    wire [31:0] pr_rsp_rdata;

    assign d_req_ready = is_periph ? pr_req_ready : dc_req_ready;
    // Single-outstanding: only one path is live, so at most one rsp pulses.
    assign d_rsp_valid = pr_rsp_valid | dc_rsp_valid;
    assign d_rsp_rdata = pr_rsp_valid ? pr_rsp_rdata : dc_rsp_rdata;

    // =====================================================================
    // dcache -> bus_arbiter (d_ port). Bypasses transparently at DCACHE_SIZE=0.
    // =====================================================================
    wire        dc_d_req_valid, dc_d_req_ready, dc_d_req_we;
    wire [1:0]  dc_d_req_size;
    wire [31:0] dc_d_req_addr, dc_d_req_wdata;
    wire        dc_d_rsp_valid, dc_d_req_atomic, dc_d_abort;
    wire [31:0] dc_d_rsp_rdata;

    dcache #(
        .DCACHE_SIZE         (DCACHE_SIZE),
        .CACHE_WAYS          (CACHE_WAYS),
        .CACHE_BLOCK         (CACHE_BLOCK),
        .DCACHE_WRITE_POLICY (DCACHE_WRITE_POLICY),
        .DCACHE_MEM_TECH     (DCACHE_MEM_TECH)
    ) u_dcache (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        // upstream slave (from lsq, memory-region only)
        .req_valid    (d_req_valid & ~is_periph),
        .req_ready    (dc_req_ready),
        .req_addr     (d_req_addr),
        .req_we       (d_req_we),
        .req_size     (d_req_size),
        .req_wdata    (d_req_wdata),
        .rsp_valid    (dc_rsp_valid),
        .rsp_rdata    (dc_rsp_rdata),
        .abort        (d_abort),          // lsq gates d_abort to memory region
        // downstream master (to bus_arbiter d_)
        .d_req_valid  (dc_d_req_valid),
        .d_req_ready  (dc_d_req_ready),
        .d_req_addr   (dc_d_req_addr),
        .d_req_we     (dc_d_req_we),
        .d_req_size   (dc_d_req_size),
        .d_req_wdata  (dc_d_req_wdata),
        .d_rsp_valid  (dc_d_rsp_valid),
        .d_rsp_rdata  (dc_d_rsp_rdata),
        .d_req_atomic (dc_d_req_atomic),
        .d_abort      (dc_d_abort)
    );

    // =====================================================================
    // Bus arbiter (2:1, data wins) -> spi_mem_ctrl.
    // =====================================================================
    wire        arb_req_valid, arb_req_ready, arb_req_we, arb_rsp_valid, arb_burst_abort;
    wire [1:0]  arb_req_size;
    wire [31:0] arb_req_addr, arb_req_wdata, arb_rsp_rdata;

    bus_arbiter u_bus_arbiter (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        // instruction master (icache)
        .i_req_valid  (ic_i_req_valid),
        .i_req_ready  (ic_i_req_ready),
        .i_req_addr   (ic_i_req_addr),
        .i_req_we     (ic_i_req_we),
        .i_req_size   (ic_i_req_size),
        .i_req_wdata  (ic_i_req_wdata),
        .i_rsp_valid  (ic_i_rsp_valid),
        .i_rsp_rdata  (ic_i_rsp_rdata),
        .i_req_atomic (ic_i_req_atomic),
        .i_abort      (ic_i_abort),
        // data master (dcache)
        .d_req_valid  (dc_d_req_valid),
        .d_req_ready  (dc_d_req_ready),
        .d_req_addr   (dc_d_req_addr),
        .d_req_we     (dc_d_req_we),
        .d_req_size   (dc_d_req_size),
        .d_req_wdata  (dc_d_req_wdata),
        .d_rsp_valid  (dc_d_rsp_valid),
        .d_rsp_rdata  (dc_d_rsp_rdata),
        .d_req_atomic (dc_d_req_atomic),
        .d_abort      (dc_d_abort),
        // downstream to spi_mem_ctrl
        .req_valid    (arb_req_valid),
        .req_ready    (arb_req_ready),
        .req_addr     (arb_req_addr),
        .req_we       (arb_req_we),
        .req_size     (arb_req_size),
        .req_wdata    (arb_req_wdata),
        .rsp_valid    (arb_rsp_valid),
        .rsp_rdata    (arb_rsp_rdata),
        .burst_abort  (arb_burst_abort)
    );

    // =====================================================================
    // SPI memory controller (spi_phy instantiated inside) -> SPI pins.
    // =====================================================================
    wire [7:0] spi_div;                  // from periph_regs (SPI_DIV, 0-clamped)

    spi_mem_ctrl #(
        .MEM_CONFIG (MEM_CONFIG)
    ) u_spi_mem_ctrl (
        .clk         (clk),
        .rst_n       (rst_n_sync),
        .req_valid   (arb_req_valid),
        .req_ready   (arb_req_ready),
        .req_addr    (arb_req_addr),
        .req_we      (arb_req_we),
        .req_size    (arb_req_size),
        .req_wdata   (arb_req_wdata),
        .rsp_valid   (arb_rsp_valid),
        .rsp_rdata   (arb_rsp_rdata),
        .burst_abort (arb_burst_abort),
        .spi_clk_div (spi_div),
        .spi_active  (dbg_spi_active),
        .sck         (sck),
        .mosi        (mosi),
        .miso        (miso),
        .cs0_n       (cs0_n),
        .cs1_n       (cs1_n)
    );

    // =====================================================================
    // Peripheral registers + sub-peripherals (data-port peripheral region).
    // =====================================================================
    wire [3:0]  periph_addr;
    wire        periph_we;
    wire [31:0] periph_wdata;
    wire        uart_access, i2c_access;
    wire [31:0] uart_rdata, i2c_rdata;

    periph_regs #(
        .SPI_CLK_DIV_RST     (SPI_CLK_DIV_RST),
        .SYS_VERSION         (8'd1),
        .CORE_ARCH_PIPE      (CORE_ARCH_PIPE),
        .ENABLE_SUBWORD      (ENABLE_SUBWORD),
        .MEM_CONFIG_FLASHRAM (MEM_CONFIG_FLASHRAM),
        .LSQ_FORWARD         (LSQ_FORWARD),
        .DCACHE_WRITEALLOC   (DCACHE_WRITEALLOC),
        .CACHE_2WAY          (CACHE_2WAY),
        .CACHE_BLOCK8        (CACHE_BLOCK8),
        .PREFETCH_DEPTH_ENC  (PREFETCH_DEPTH_ENC),
        .LSQ_DEPTH_ENC       (LSQ_DEPTH_ENC),
        .ICACHE_SIZE_ENC     (ICACHE_SIZE_ENC),
        .DCACHE_SIZE_ENC     (DCACHE_SIZE_ENC),
        .ICACHE_MEM_TECH_ENC (ICACHE_MEM_TECH[2:0]),
        .DCACHE_MEM_TECH_ENC (DCACHE_MEM_TECH[2:0])
    ) u_periph_regs (
        .clk          (clk),
        .rst_n        (rst_n_sync),
        // peripheral-bus slave (from data-port demux)
        .req_valid    (d_req_valid & is_periph),
        .req_we       (d_req_we),
        .req_addr     (d_req_addr[7:0]),
        .req_size     (d_req_size),
        .req_wdata    (d_req_wdata),
        .req_ready    (pr_req_ready),
        .rsp_valid    (pr_rsp_valid),
        .rsp_rdata    (pr_rsp_rdata),
        // register strobe bus to sub-peripherals
        .periph_addr  (periph_addr),
        .periph_we    (periph_we),
        .periph_wdata (periph_wdata),
        .uart_access  (uart_access),
        .i2c_access   (i2c_access),
        .uart_rdata   (uart_rdata),
        .i2c_rdata    (i2c_rdata),
        // to spi_mem_ctrl
        .spi_div      (spi_div)
    );

    uart #(
        .OPT_GOAL (OPT_GOAL),
        .DIV_RST  (UART_DIV_RST)
    ) u_uart (
        .clk        (clk),
        .rst_n      (rst_n_sync),
        .access     (uart_access),
        .addr       (periph_addr),
        .we         (periph_we),
        .wdata      (periph_wdata),
        .rdata      (uart_rdata),
        .tx         (uart_tx),
        .rx         (uart_rx),
        .rx_valid_o (dbg_rx_valid)
    );

    i2c_master u_i2c_master (
        .clk    (clk),
        .rst_n  (rst_n_sync),
        .access (i2c_access),
        .addr   (periph_addr),
        .we     (periph_we),
        .wdata  (periph_wdata),
        .rdata  (i2c_rdata),
        .scl_i  (scl_i),
        .sda_i  (sda_i),
        .scl_oe (scl_oe),
        .sda_oe (sda_oe)
    );

    // =====================================================================
    // Debug taps (§7).
    // =====================================================================
    assign dbg_fetch_stall = core_fetch_stall;
    assign dbg_mem_stall   = load_pending;
    assign dbg_lsq_busy    = lsq_busy;

    // dbg_retire: heartbeat flop, toggles once per retired instruction.
    reg dbg_retire_q;
    always @(posedge clk or negedge rst_n_sync) begin
        if (!rst_n_sync)      dbg_retire_q <= 1'b0;
        else if (core_retire) dbg_retire_q <= ~dbg_retire_q;
    end
    assign dbg_retire = dbg_retire_q;

    // lsq.d_req_atomic is tied 0 upstream; the arbiter's atomic lock comes from
    // the caches, not the LSQ. Collect the unused output to suppress warnings.
    wire _unused = &{1'b0, d_req_atomic};

endmodule

`default_nettype wire
