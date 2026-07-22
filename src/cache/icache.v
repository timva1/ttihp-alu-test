// icache.v — read-only, optional instruction cache (§5.4).
//
// A man-in-the-middle on the §5.1 instruction bus:
//
//   prefetch ─(upstream slave)─ icache ─(downstream master)─ bus_arbiter.i_* ─ spi
//
// Upstream it is the slave the prefetch unit already drives (read-only:
// req_we/req_wdata tied 0 upstream, req_size word, single outstanding).
// Downstream it is the instruction master into the arbiter's i_* port, issuing
// atomic line fills. Hits are answered in one cycle and never reach the arbiter;
// misses fill the whole line as one atomic SPI burst, then answer.
//
// Read-only by construction: no write/invalidate/snoop path. Instructions are
// assumed never to go stale (only reset clears the cache) — safe under FLASH_RAM
// and the documented self-modifying-code caveat under RAM_ONLY (§5.4).
//
// ICACHE_SIZE = 0 (default) makes this a pure pass-through with zero flops.
// Tag/valid/data live in the generic cache_mem.v storage submodule, whose
// technology is chosen by ICACHE_MEM_TECH (§3, captured in SYS_ID §6).
//
// See docs/microarchitecture/icache.md (refines docs/architecture.md §5.4, §5.1,
// §4.4, §3, §6, §8).

`default_nettype none

module icache #(
    parameter integer ICACHE_SIZE     = 0,   // 0/32/64/128/256 bytes; 0 = bypass
    parameter integer CACHE_WAYS      = 1,   // 1 | 2
    parameter integer CACHE_BLOCK     = 4,   // 4 | 8 bytes
    parameter integer ICACHE_MEM_TECH = 0    // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Upstream slave port (from prefetch) — §5.1 ----
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [31:0] req_addr,
    input  wire        req_we,         // tied 0 upstream (read-only)
    input  wire [1:0]  req_size,       // word
    input  wire [31:0] req_wdata,      // tied 0 upstream
    output wire        rsp_valid,
    output wire [31:0] rsp_rdata,
    input  wire        abort,          // prefetch burst tear-down (halt/redirect)

    // ---- Downstream master port (to bus_arbiter i_*) — §5.1 ----
    output wire        i_req_valid,
    input  wire        i_req_ready,
    output wire [31:0] i_req_addr,
    output wire        i_req_we,       // tied 0
    output wire [1:0]  i_req_size,     // word
    output wire [31:0] i_req_wdata,    // tied 0
    input  wire        i_rsp_valid,
    input  wire [31:0] i_rsp_rdata,
    output wire        i_req_atomic,   // 1 = non-final beat of an atomic fill group
    output wire        i_abort         // held-burst tear-down (gated off during fill)
);

    generate
    if (ICACHE_SIZE == 0) begin : g_bypass
        // ---------------------------------------------------------------------
        // Bypass: wire the upstream port straight through to the arbiter. Zero
        // flops, identical core-side contract as a cache-less build (§5.4).
        // ---------------------------------------------------------------------
        assign i_req_valid  = req_valid;
        assign i_req_addr   = req_addr;
        assign i_req_we     = req_we;
        assign i_req_size   = req_size;
        assign i_req_wdata  = req_wdata;
        assign i_req_atomic = 1'b0;
        assign i_abort      = abort;

        assign req_ready    = i_req_ready;
        assign rsp_valid    = i_rsp_valid;
        assign rsp_rdata    = i_rsp_rdata;

        wire _unused = &{1'b0, clk, rst_n};

    end else begin : g_cache
        // ---------------------------------------------------------------------
        // Geometry (§5.4). SETS is always a power of two for the legal parameter
        // combinations; all combinations yield SETS >= 2.
        // ---------------------------------------------------------------------
        function integer clog2;
            input integer value;
            integer i;
            begin
                clog2 = 0;
                for (i = value - 1; i > 0; i = i >> 1)
                    clog2 = clog2 + 1;
            end
        endfunction

        localparam integer SETS           = ICACHE_SIZE / (CACHE_WAYS * CACHE_BLOCK);
        localparam integer WORDS_PER_LINE = CACHE_BLOCK / 4;              // 1 | 2
        localparam integer OFFW           = clog2(CACHE_BLOCK);           // 2 | 3
        localparam integer IDXW           = clog2(SETS);
        localparam integer TAGW           = 32 - OFFW - IDXW;
        localparam integer LINEW          = WORDS_PER_LINE * 32;
        localparam         LAST_BEAT      = WORDS_PER_LINE - 1;           // 0 | 1
        localparam [31:0]  BLK_MASK       = ~((32'd1 << OFFW) - 32'd1);   // clears block offset

        // FSM states.
        localparam [2:0] S_IDLE      = 3'd0,
                         S_HIT       = 3'd1,
                         S_FILL_REQ  = 3'd2,
                         S_FILL_RSP  = 3'd3,
                         S_MISS_RESP = 3'd4;

        // ---------------------------------------------------------------------
        // State.
        // ---------------------------------------------------------------------
        reg  [2:0]  state;
        reg  [31:0] cur_addr;         // latched request address (stable during fill)
        reg  [31:0] hit_word;         // latched hit data (req_addr may change in S_HIT)
        reg         victim_r;         // way being filled (0 for direct-mapped)
        reg         beat;             // fill beat index (0..LAST_BEAT)
        reg  [31:0] fill_buf [0:WORDS_PER_LINE-1];

        integer bi;

        // ---------------------------------------------------------------------
        // Address fields of the *incoming* request (combinational; sampled at
        // accept) and of the *latched* request (for fill/commit).
        // ---------------------------------------------------------------------
        wire [IDXW-1:0] req_index = req_addr[OFFW +: IDXW];
        wire [TAGW-1:0] req_tag   = req_addr[31 -: TAGW];
        wire [IDXW-1:0] cur_index = cur_addr[OFFW +: IDXW];
        wire [TAGW-1:0] cur_tag   = cur_addr[31 -: TAGW];

        // ---------------------------------------------------------------------
        // Per-way storage (cache_mem): read all ways at the request index in
        // parallel (async), write only the victim way at fill commit.
        // ---------------------------------------------------------------------
        wire [CACHE_WAYS*TAGW-1:0]  tag_rd_flat;
        wire [CACHE_WAYS-1:0]       valid_rd_flat;
        wire [CACHE_WAYS*LINEW-1:0] data_rd_flat;
        wire [CACHE_WAYS-1:0]       way_hit_flat;
        wire [CACHE_WAYS-1:0]       commit_we;

        // Fill commit: the last beat's response has arrived — write the line.
        wire fill_commit = (state == S_FILL_RSP) && i_rsp_valid && (beat == LAST_BEAT);

        // Whole-line write data: registered fill_buf words, with the current
        // beat's slot taken from the live response (avoids a one-cycle delay).
        reg [LINEW-1:0] line_commit;
        always @(*) begin
            for (bi = 0; bi < WORDS_PER_LINE; bi = bi + 1)
                line_commit[bi*32 +: 32] = fill_buf[bi];
            line_commit[beat*32 +: 32] = i_rsp_rdata;
        end

        genvar w;
        for (w = 0; w < CACHE_WAYS; w = w + 1) begin : g_way
            cache_mem #(.WIDTH(TAGW), .DEPTH(SETS), .MEM_TECH(ICACHE_MEM_TECH),
                        .CLEAR_ON_RESET(0), .ADDR_W(IDXW)) u_tag (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(tag_rd_flat[w*TAGW +: TAGW]),
                .we(commit_we[w]), .waddr(cur_index), .wdata(cur_tag)
            );
            cache_mem #(.WIDTH(LINEW), .DEPTH(SETS), .MEM_TECH(ICACHE_MEM_TECH),
                        .CLEAR_ON_RESET(0), .ADDR_W(IDXW)) u_data (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(data_rd_flat[w*LINEW +: LINEW]),
                .we(commit_we[w]), .waddr(cur_index), .wdata(line_commit)
            );
            cache_mem #(.WIDTH(1), .DEPTH(SETS), .MEM_TECH(ICACHE_MEM_TECH),
                        .CLEAR_ON_RESET(1), .ADDR_W(IDXW)) u_valid (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(valid_rd_flat[w]),
                .we(commit_we[w]), .waddr(cur_index), .wdata(1'b1)
            );

            assign way_hit_flat[w] =
                valid_rd_flat[w] && (tag_rd_flat[w*TAGW +: TAGW] == req_tag);
            assign commit_we[w] = fill_commit && (victim_r == w[0]);
        end

        // ---------------------------------------------------------------------
        // Hit detect and word select (combinational, valid at accept).
        // ---------------------------------------------------------------------
        wire hit     = |way_hit_flat;
        wire hit_way = (CACHE_WAYS == 2) ? way_hit_flat[CACHE_WAYS-1] : 1'b0;

        wire [LINEW-1:0] hit_line = data_rd_flat[hit_way*LINEW +: LINEW];
        wire             req_wsel = (WORDS_PER_LINE == 2) ? req_addr[2] : 1'b0;
        wire [31:0]      hit_word_c = hit_line[req_wsel*32 +: 32];

        wire cur_wsel   = (WORDS_PER_LINE == 2) ? cur_addr[2] : 1'b0;
        wire [31:0] miss_word = fill_buf[cur_wsel];

        // ---------------------------------------------------------------------
        // Victim selection: first invalid way, else the LRU way (§5.4).
        // ---------------------------------------------------------------------
        wire victim_way;
        if (CACHE_WAYS == 2) begin : g_lru
            reg lru_mem [0:SETS-1];    // way to evict next; written before first use
            wire lru_bit = lru_mem[req_index];

            assign victim_way = !valid_rd_flat[0] ? 1'b0 :
                                !valid_rd_flat[1] ? 1'b1 : lru_bit;

            // On any touch of a way, the *other* way becomes the next victim.
            wire hit_accept = (state == S_IDLE) && req_valid && hit;
            always @(posedge clk) begin
                if (hit_accept)   lru_mem[req_index] <= ~hit_way;
                if (fill_commit)  lru_mem[cur_index] <= ~victim_r;
            end
        end else begin : g_dm
            assign victim_way = 1'b0;  // direct-mapped: no replacement state
        end

        // ---------------------------------------------------------------------
        // Upstream/downstream combinational outputs.
        // ---------------------------------------------------------------------
        wire accept = (state == S_IDLE) && req_valid;   // req_ready is 1 only in S_IDLE

        assign req_ready = (state == S_IDLE);
        assign rsp_valid = (state == S_HIT) || (state == S_MISS_RESP);
        assign rsp_rdata = (state == S_HIT) ? hit_word : miss_word;

        // Fill address = line base + this beat's word offset.
        wire [31:0] cur_line_base = cur_addr & BLK_MASK;
        wire [31:0] fill_addr     = cur_line_base | (beat ? 32'd4 : 32'd0);

        assign i_req_valid  = (state == S_FILL_REQ);
        assign i_req_addr   = fill_addr;
        assign i_req_we     = 1'b0;
        assign i_req_size   = 2'b10;                     // word
        assign i_req_wdata  = 32'b0;
        assign i_req_atomic = (state == S_FILL_REQ) && (beat != LAST_BEAT);

        // Abort only tears down a *held/idle* burst — never an in-flight fill,
        // which would break the arbiter's pinned grant and the burst's CS run.
        wire fill_active = (state == S_FILL_REQ) || (state == S_FILL_RSP);
        assign i_abort    = abort && !fill_active;

        // ---------------------------------------------------------------------
        // Sequential FSM. Exactly one upstream response per accepted request.
        // ---------------------------------------------------------------------
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                state    <= S_IDLE;
                cur_addr <= 32'b0;
                hit_word <= 32'b0;
                victim_r <= 1'b0;
                beat     <= 1'b0;
                for (bi = 0; bi < WORDS_PER_LINE; bi = bi + 1)
                    fill_buf[bi] <= 32'b0;
            end else begin
                case (state)
                    S_IDLE: begin
                        if (accept) begin
                            cur_addr <= req_addr;
                            if (hit) begin
                                hit_word <= hit_word_c;
                                state    <= S_HIT;
                            end else begin
                                victim_r <= victim_way;
                                beat     <= 1'b0;
                                state    <= S_FILL_REQ;
                            end
                        end
                    end

                    S_HIT: state <= S_IDLE;

                    S_FILL_REQ: begin
                        if (i_req_ready)
                            state <= S_FILL_RSP;
                    end

                    S_FILL_RSP: begin
                        if (i_rsp_valid) begin
                            fill_buf[beat] <= i_rsp_rdata;
                            if (beat == LAST_BEAT) begin
                                state <= S_MISS_RESP;   // line committed via commit_we
                            end else begin
                                beat  <= beat + 1'b1;
                                state <= S_FILL_REQ;
                            end
                        end
                    end

                    S_MISS_RESP: state <= S_IDLE;

                    default: state <= S_IDLE;
                endcase
            end
        end

        // Instruction side is read-only: these upstream inputs are accepted but
        // unused (kept for a uniform §5.1 port), tie into one lint sink.
        wire _unused = &{1'b0, req_we, req_size, req_wdata};

    end
    endgenerate

endmodule

`default_nettype wire
