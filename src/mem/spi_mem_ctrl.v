// spi_mem_ctrl.v — SPI command layer + burst logic.
//
// The command/burst layer of the SPI stack (replaces the retired, unverified
// spi_master.v). It sits between the internal bus (post-arbiter, §5.1) and
// spi_phy.v, which it instantiates internally, and owns everything the PHY does
// not: command framing (03h read / 02h write), 24-bit address emission,
// chip-select ownership (CS0_n/CS1_n), burst continuation, and CS deselect
// timing. Its boundary exposes the physical SPI bus, so soc_top only wires pins.
//
// Byte ordering is little-endian: SPI address A holds the least-significant
// byte, so the first read byte lands in rdata[7:0] and the first write byte is
// wdata[7:0]. The 24-bit SPI address is addr[23:0]; addr[29:24] are ignored
// (16 MB aliasing). Chip select maps from region addr[31:30] per MEM_CONFIG.
//
// Upstream decode (§5.1) guarantees the controller only ever sees
// code/data-region accesses, and that writes to the read-only code region are
// halted before reaching here — so a store always targets an SRAM CS and 02h is
// issued unconditionally.
//
// See docs/microarchitecture/spi_mem_ctrl.md (refines docs/architecture.md
// §5.1, §5.2, §6.4, §8).

`default_nettype none

module spi_mem_ctrl #(
    parameter MEM_CONFIG = "FLASH_RAM"   // "FLASH_RAM" | "RAM_ONLY"
) (
    input  wire        clk,
    input  wire        rst_n,        // async active-low

    // Internal-bus slave (single outstanding, §5.1)
    input  wire        req_valid,
    output wire        req_ready,    // comb: high in IDLE and HOLD
    input  wire [31:0] req_addr,
    input  wire        req_we,       // 1 = store
    input  wire [1:0]  req_size,     // 00=byte, 01=half, 10=word
    input  wire [31:0] req_wdata,    // LSB-aligned
    output reg         rsp_valid,    // 1-cycle pulse: read data valid / write done
    output reg  [31:0] rsp_rdata,    // LSB-aligned (unused upper lanes = 0)

    input  wire        burst_abort,  // force CS deselect at word granularity
    input  wire [7:0]  spi_clk_div,  // SPI_DIV (§6.4); latched at CS assertion
    output wire        spi_active,   // any CS_n low -> dbg_spi_active (§7)

    // Physical SPI bus (spi_phy instantiated inside)
    output wire        sck,
    output wire        mosi,
    input  wire        miso,
    output reg         cs0_n,
    output reg         cs1_n
);

    // ---------------------------------------------------------------------
    // SPI command opcodes (§5.2). Same opcodes on 25-series NOR flash and
    // 23-series serial SRAM, 24-bit address.
    // ---------------------------------------------------------------------
    localparam [7:0] CMD_READ  = 8'h03;
    localparam [7:0] CMD_WRITE = 8'h02;

    // ---------------------------------------------------------------------
    // FSM states.
    // ---------------------------------------------------------------------
    localparam [2:0] S_IDLE      = 3'd0;
    localparam [2:0] S_CMD       = 3'd1;
    localparam [2:0] S_ADDR      = 3'd2;
    localparam [2:0] S_DATA      = 3'd3;
    localparam [2:0] S_WORD_DONE = 3'd4;
    localparam [2:0] S_HOLD      = 3'd5;
    localparam [2:0] S_DESELECT  = 3'd6;

    reg [2:0] state;

    // ---------------------------------------------------------------------
    // spi_phy instance (owns SCK/MOSI/MISO shifting + SCK divider).
    // ---------------------------------------------------------------------
    reg  [7:0] phy_tx;
    reg        phy_start;
    wire       phy_busy;
    wire       phy_done;
    wire [7:0] phy_rx;
    wire [7:0] eff_div;

    // Divisor latched at CS assertion; fed to the PHY for the whole frame so a
    // SPI_DIV write only takes effect at the next CS assertion (§6.4).
    reg [7:0] div_frame;

    spi_phy phy (
        .clk     (clk),
        .rst_n   (rst_n),
        .div     (div_frame),
        .start   (phy_start),
        .tx_byte (phy_tx),
        .busy    (phy_busy),
        .done    (phy_done),
        .rx_byte (phy_rx),
        .eff_div (eff_div),
        .sck     (sck),
        .mosi    (mosi),
        .miso    (miso)
    );

    // ---------------------------------------------------------------------
    // Per-frame request context, captured when a request is accepted.
    // ---------------------------------------------------------------------
    reg        cur_we;
    reg        cur_cs;         // 0 = CS0, 1 = CS1 (selected chip for this frame)
    reg [23:0] cur_spi_addr;
    reg [1:0]  cur_size;
    reg [31:0] cur_wdata;
    reg [31:0] rx_accum;       // assembled read data, filled lane by lane

    // Retained context of the last completed word, for the burst-continuation
    // check in HOLD.
    reg        last_we;
    reg        last_cs;
    reg [23:0] last_spi_addr;
    reg [1:0]  last_size;

    // Byte-phase sequencing.
    reg [1:0]  byte_idx;       // index within the current CMD/ADDR/DATA phase
    reg        byte_active;    // a PHY transfer has been launched and is pending

    // Deselect down-counter (one SCK period = 2*eff_div sysclk cycles).
    reg [8:0]  desel_cnt;

    // ---------------------------------------------------------------------
    // Combinational request decode (§5.2). The selected chip, the SPI address,
    // and the number of data bytes for the request currently on the bus.
    // ---------------------------------------------------------------------
    wire [23:0] req_spi_addr = req_addr[23:0];
    // FLASH_RAM: code region (addr[31:30]==00) -> CS0, data region -> CS1.
    // RAM_ONLY: everything -> CS0 (CS1 tied inactive).
    wire req_cs = (MEM_CONFIG == "RAM_ONLY") ? 1'b0 : req_addr[30];
    wire [2:0] req_nbytes = (req_size == 2'b00) ? 3'd1 :
                            (req_size == 2'b01) ? 3'd2 : 3'd4;
    wire [2:0] cur_nbytes = (cur_size == 2'b00) ? 3'd1 :
                            (cur_size == 2'b01) ? 3'd2 : 3'd4;

    // Consecutive-address check for burst continuation, on the (CS, SPI addr)
    // pair — never the 32-bit bus address (§5.2). The 25-bit add exposes a
    // carry out of bit 23, which catches the RAM_ONLY wrap (0xFFFFFC+4 ->
    // 0x000000); the FLASH_RAM region boundary is caught by the CS compare.
    wire [24:0] next_addr = {1'b0, last_spi_addr} +
                            {22'd0, (last_size == 2'b00) ? 3'd1 :
                                    (last_size == 2'b01) ? 3'd2 : 3'd4};
    wire can_continue = !burst_abort
                     && (req_we == last_we)
                     && (req_cs == last_cs)
                     && (next_addr[24] == 1'b0)
                     && (next_addr[23:0] == req_spi_addr);

    // Ready in IDLE (begin a fresh frame) and in HOLD *only* for a qualifying
    // continuation. A non-continuable request waiting in HOLD is deliberately
    // not accepted here: the controller deselects and re-accepts it fresh from
    // IDLE, so it never latches a request it cannot immediately serve.
    assign req_ready  = (state == S_IDLE) ||
                        (state == S_HOLD && can_continue);
    assign spi_active = ~(cs0_n & cs1_n);

    // A request is accepted this cycle.
    wire accept = req_valid && req_ready;

    // ---------------------------------------------------------------------
    // Main FSM.
    // ---------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state         <= S_IDLE;
            cs0_n         <= 1'b1;
            cs1_n         <= 1'b1;
            phy_start     <= 1'b0;
            phy_tx        <= 8'd0;
            div_frame     <= 8'd0;
            cur_we        <= 1'b0;
            cur_cs        <= 1'b0;
            cur_spi_addr  <= 24'd0;
            cur_size      <= 2'b00;
            cur_wdata     <= 32'd0;
            rx_accum      <= 32'd0;
            last_we       <= 1'b0;
            last_cs       <= 1'b0;
            last_spi_addr <= 24'd0;
            last_size     <= 2'b00;
            byte_idx      <= 2'd0;
            byte_active   <= 1'b0;
            desel_cnt     <= 9'd0;
            rsp_valid     <= 1'b0;
            rsp_rdata     <= 32'd0;
        end else begin
            // Defaults: single-cycle pulses.
            phy_start <= 1'b0;
            rsp_valid <= 1'b0;

            case (state)
                // -------------------------------------------------------------
                S_IDLE: begin
                    if (accept) begin
                        div_frame    <= spi_clk_div;
                        cur_we       <= req_we;
                        cur_cs       <= req_cs;
                        cur_spi_addr <= req_spi_addr;
                        cur_size     <= req_size;
                        cur_wdata    <= req_wdata;
                        rx_accum     <= 32'd0;
                        // Assert the selected chip select.
                        cs0_n        <= (req_cs == 1'b0) ? 1'b0 : 1'b1;
                        cs1_n        <= (MEM_CONFIG == "RAM_ONLY") ? 1'b1 :
                                        (req_cs == 1'b1) ? 1'b0 : 1'b1;
                        // Launch the command byte.
                        phy_tx       <= req_we ? CMD_WRITE : CMD_READ;
                        phy_start    <= 1'b1;
                        byte_active  <= 1'b1;
                        byte_idx     <= 2'd0;
                        state        <= S_CMD;
                    end
                end

                // -------------------------------------------------------------
                // Command byte (1). On completion, launch address byte 0.
                S_CMD: begin
                    if (phy_done) begin
                        phy_tx      <= cur_spi_addr[23:16];
                        phy_start   <= 1'b1;
                        byte_active <= 1'b1;
                        byte_idx    <= 2'd0;
                        state       <= S_ADDR;
                    end
                end

                // -------------------------------------------------------------
                // Address bytes (3, MSB first).
                S_ADDR: begin
                    if (phy_done) begin
                        if (byte_idx == 2'd2) begin
                            // Address done; launch the first data byte.
                            phy_tx      <= cur_we ? cur_wdata[7:0] : 8'h00;
                            phy_start   <= 1'b1;
                            byte_active <= 1'b1;
                            byte_idx    <= 2'd0;
                            state       <= S_DATA;
                        end else begin
                            // Next address byte: [15:8] then [7:0].
                            phy_tx      <= (byte_idx == 2'd0) ? cur_spi_addr[15:8]
                                                             : cur_spi_addr[7:0];
                            phy_start   <= 1'b1;
                            byte_active <= 1'b1;
                            byte_idx    <= byte_idx + 2'd1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Data bytes (N = 1<<size, little-endian lanes).
                S_DATA: begin
                    if (phy_done) begin
                        // Capture the just-received byte into its lane (reads).
                        case (byte_idx)
                            2'd0: rx_accum[7:0]   <= phy_rx;
                            2'd1: rx_accum[15:8]  <= phy_rx;
                            2'd2: rx_accum[23:16] <= phy_rx;
                            2'd3: rx_accum[31:24] <= phy_rx;
                        endcase

                        if (byte_idx == cur_nbytes - 3'd1) begin
                            byte_active <= 1'b0;
                            state       <= S_WORD_DONE;
                        end else begin
                            // Launch the next data byte.
                            case (byte_idx)
                                2'd0: phy_tx <= cur_we ? cur_wdata[15:8]  : 8'h00;
                                2'd1: phy_tx <= cur_we ? cur_wdata[23:16] : 8'h00;
                                default: phy_tx <= cur_we ? cur_wdata[31:24] : 8'h00;
                            endcase
                            phy_start   <= 1'b1;
                            byte_active <= 1'b1;
                            byte_idx    <= byte_idx + 2'd1;
                        end
                    end
                end

                // -------------------------------------------------------------
                // Word complete: pulse the response, retain context for the
                // burst-continuation check, drop into HOLD (CS stays low).
                S_WORD_DONE: begin
                    rsp_valid     <= 1'b1;
                    // For reads, the final byte's capture (registered above) is
                    // now visible in rx_accum; drive it out with the response.
                    rsp_rdata     <= cur_we ? 32'd0 : rx_accum;
                    last_we       <= cur_we;
                    last_cs       <= cur_cs;
                    last_spi_addr <= cur_spi_addr;
                    last_size     <= cur_size;
                    state         <= S_HOLD;
                end

                // -------------------------------------------------------------
                // Hold with CS low, awaiting a qualifying continuation or a
                // break. `accept` here implies `can_continue` (req_ready only
                // rises in HOLD for a continuation).
                S_HOLD: begin
                    if (accept) begin
                        // Continue: CS stays low, skip cmd+addr, go straight to
                        // the data phase for the next word.
                        cur_we       <= req_we;
                        cur_cs       <= req_cs;
                        cur_spi_addr <= req_spi_addr;
                        cur_size     <= req_size;
                        cur_wdata    <= req_wdata;
                        rx_accum     <= 32'd0;
                        phy_tx       <= req_we ? req_wdata[7:0] : 8'h00;
                        phy_start    <= 1'b1;
                        byte_active  <= 1'b1;
                        byte_idx     <= 2'd0;
                        state        <= S_DATA;
                    end else if (burst_abort || req_valid) begin
                        // Break: an abort, or a request we cannot continue
                        // (kept pending, re-accepted fresh from IDLE). Deselect.
                        cs0_n     <= 1'b1;
                        cs1_n     <= 1'b1;
                        desel_cnt <= {eff_div, 1'b0};   // 2*eff_div sysclk cycles
                        state     <= S_DESELECT;
                    end
                    // else: no request, no abort -> keep CS low and wait.
                end

                // -------------------------------------------------------------
                // CS deselect: hold CS high for one SCK period, then IDLE.
                S_DESELECT: begin
                    if (desel_cnt == 9'd0)
                        state <= S_IDLE;
                    else
                        desel_cnt <= desel_cnt - 9'd1;
                end

                default: state <= S_IDLE;
            endcase
        end
    end

    // byte_active is retained for readability/waveforms; suppress lint on the
    // unused read of it (the FSM sequences purely on phy_done + byte_idx).
    wire _unused = &{1'b0, byte_active, req_nbytes, 1'b0};

endmodule

`default_nettype wire
