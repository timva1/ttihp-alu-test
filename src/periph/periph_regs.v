// periph_regs.v — peripheral register decode / bus response.
//
// The single slave on the peripheral bus (data port only, region
// 0x8000_0000..0xBFFF_FFFF, already selected by soc_top's req_addr[31:30]
// region decode). It does the coarse "which peripheral" decode on
// req_addr[7:4], forwards the common single-cycle register-access strobe
// (access + addr[3:0] + we + wdata) that uart.v and i2c_master.v already
// consume, owns the two leaf registers SPI_DIV and SYS_ID directly, muxes read
// data, and forms the bus response (req_ready / rsp_valid / rsp_rdata) — so
// soc_top stays a pure region router.
//
// Fine decode among a peripheral's own registers stays inside that peripheral;
// this module only picks the peripheral and drives one strobe. Datapath/policy
// live in the peripherals, the address map and bus handshake live here.
//
// See docs/microarchitecture/periph_regs.md (refines docs/architecture.md
// Sections 6, 6.4, 5.1 and 8).

module periph_regs #(
    // SPI_DIV reset value (Section 6.4 / Section 3)
    parameter [7:0] SPI_CLK_DIV_RST = 8'd4,
    // SYS_ID version field (bits[31:24])
    parameter [7:0] SYS_VERSION     = 8'd1,
    // fingerprint sources (plumbed pre-encoded from soc_top; -> SYS_ID[23:0]).
    // Explicit [0:0] ranges are load-bearing: without them a parameter overridden
    // with a wider value (e.g. soc_top's `integer` params) inflates to that width
    // and corrupts the fingerprint concatenation below.
    parameter [0:0] CORE_ARCH_PIPE      = 1'b0,  // 0=MULTICYCLE, 1=PIPELINED
    parameter [0:0] ENABLE_SUBWORD      = 1'b1,
    parameter [0:0] MEM_CONFIG_FLASHRAM = 1'b1,  // 0=RAM_ONLY, 1=FLASH_RAM
    parameter [0:0] LSQ_FORWARD         = 1'b1,
    parameter [0:0] DCACHE_WRITEALLOC   = 1'b0,  // 0=WRITETHROUGH, 1=WRITEALLOCATE
    parameter [0:0] CACHE_2WAY          = 1'b0,  // 0=1-way, 1=2-way
    parameter [0:0] CACHE_BLOCK8        = 1'b0,  // 0=4B, 1=8B
    parameter [1:0] PREFETCH_DEPTH_ENC  = 2'd1,  // 0/2/4/8 -> 0..3
    parameter [1:0] LSQ_DEPTH_ENC       = 2'd1,  // 0/2/4/8 -> 0..3
    parameter [2:0] ICACHE_SIZE_ENC     = 3'd0,  // 0/32/64/128/256 -> 0..4
    parameter [2:0] DCACHE_SIZE_ENC     = 3'd0,  // 0/32/64/128/256 -> 0..4
    parameter [2:0] ICACHE_MEM_TECH_ENC = 3'd0,  // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA (Section 5.4)
    parameter [2:0] DCACHE_MEM_TECH_ENC = 3'd0   // same encoding, independent
) (
    input  wire        clk,
    input  wire        rst_n,            // async active-low

    // ---- peripheral-bus slave (internal-bus protocol, Section 5.1) ----------
    input  wire        req_valid,        // request present (region already peripheral)
    input  wire        req_we,           // 1 = store
    input  wire [7:0]  req_addr,         // req_addr[7:0]: offset within the peripheral region
    input  wire [1:0]  req_size,         // accepted, unused (word-only map)
    input  wire [31:0] req_wdata,        // store data, LSB-aligned
    output wire        req_ready,        // constant 1 — registers never stall
    output reg         rsp_valid,        // 1-cycle pulse: read data valid / write complete
    output reg  [31:0] rsp_rdata,        // load data

    // ---- register-access strobe to the sub-peripherals ----------------------
    // addr/we/wdata are broadcast to both; only the matching *_access pulses.
    output wire [3:0]  periph_addr,      // = req_addr[3:0]
    output wire        periph_we,
    output wire [31:0] periph_wdata,
    output wire        uart_access,      // strobe: this cycle's access hits the UART window
    output wire        i2c_access,       // strobe: this cycle's access hits the I2C window
    input  wire [31:0] uart_rdata,       // combinational read data from uart.v       (pre-edge)
    input  wire [31:0] i2c_rdata,        // combinational read data from i2c_master.v  (pre-edge)

    // ---- to spi_mem_ctrl ----------------------------------------------------
    output wire [7:0]  spi_div           // current SPI_DIV (0-clamped), sampled at CS
);

    // ---- coarse region decode on req_addr[7:4] ------------------------------
    localparam [3:0] REGION_UART = 4'h0;   // 0x00..0x0F
    localparam [3:0] REGION_I2C  = 4'h1;   // 0x10..0x1F
    localparam [3:0] REGION_SPI  = 4'h2;   // 0x20..0x2F (SPI_DIV @0x20, SYS_ID @0x24)

    // leaf offsets within the SPI region (req_addr[3:0])
    localparam [3:0] SPI_OFF_DIV = 4'h0;   // 0x20
    localparam [3:0] SPI_OFF_ID  = 4'h4;   // 0x24

    wire [3:0] region = req_addr[7:4];
    wire       accepted = req_valid;       // req_ready is a constant 1 (below)

    wire sel_uart   = (region == REGION_UART);
    wire sel_i2c    = (region == REGION_I2C);
    wire sel_spidiv = (region == REGION_SPI) & (req_addr[3:0] == SPI_OFF_DIV);
    wire sel_sysid  = (region == REGION_SPI) & (req_addr[3:0] == SPI_OFF_ID);

    // ---- bus handshake / strobe fan-out -------------------------------------
    assign req_ready    = 1'b1;            // registers never stall
    assign periph_addr  = req_addr[3:0];
    assign periph_we    = req_we;
    assign periph_wdata = req_wdata;
    assign uart_access  = accepted & sel_uart;
    assign i2c_access   = accepted & sel_i2c;

    // ---- SPI_DIV register (0-clamped on write, Section 6.4) -----------------
    reg [7:0] spi_div_r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n)
            spi_div_r <= SPI_CLK_DIV_RST;
        else if (accepted & req_we & sel_spidiv)
            spi_div_r <= (req_wdata[7:0] == 8'd0) ? 8'd1 : req_wdata[7:0];
    end
    assign spi_div = spi_div_r;

    // ---- SYS_ID constant (lossless fingerprint, see microarch doc) ----------
    wire [23:0] fingerprint = {
        1'b0,                   // [23]    reserved (read 0)
        DCACHE_MEM_TECH_ENC,    // [22:20]
        ICACHE_MEM_TECH_ENC,    // [19:17]
        DCACHE_SIZE_ENC,        // [16:14]
        ICACHE_SIZE_ENC,        // [13:11]
        LSQ_DEPTH_ENC,          // [10:9]
        PREFETCH_DEPTH_ENC,     // [8:7]
        CACHE_BLOCK8,           // [6]
        CACHE_2WAY,             // [5]
        DCACHE_WRITEALLOC,      // [4]
        LSQ_FORWARD,            // [3]
        MEM_CONFIG_FLASHRAM,    // [2]
        ENABLE_SUBWORD,         // [1]
        CORE_ARCH_PIPE          // [0]
    };
    wire [31:0] sys_id = {SYS_VERSION, fingerprint};

    // ---- read mux (combinational from pre-edge state) -----------------------
    reg [31:0] rdata;
    always @(*) begin
        if      (sel_uart)   rdata = uart_rdata;
        else if (sel_i2c)    rdata = i2c_rdata;
        else if (sel_spidiv) rdata = {24'b0, spi_div_r};
        else if (sel_sysid)  rdata = sys_id;
        else                 rdata = 32'b0;   // undefined offset: read 0 (Section 6)
    end

    // ---- bus response: 1-cycle rsp_valid + registered rdata -----------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rsp_valid <= 1'b0;
            rsp_rdata <= 32'b0;
        end else begin
            rsp_valid <= accepted;         // one pulse per accepted request (read or write)
            rsp_rdata <= rdata;            // pre-edge snapshot; side-effects fire this edge too
        end
    end

    // req_size accepted but unused (word-only map).
    wire _unused = &{1'b0, req_size};

endmodule
