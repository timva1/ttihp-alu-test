// dcache.v — write-through, optional data cache (§5.4).
//
// An inline transparent block on the §5.1 data bus:
//
//   lsq ─(upstream slave)─ dcache ─(downstream master)─ bus_arbiter.d_* ─ spi
//
// Upstream it is the data slave the LSQ already drives; unlike the I$, req_we /
// req_size / req_wdata are live (loads and sub-word stores). Downstream it is the
// data master into the arbiter's d_* port, issuing atomic line fills and posting
// stores. Load hits answer in one cycle and never reach the arbiter; load misses
// fill the whole line as one atomic SPI burst, then answer.
//
// Write-through, always: every store posts to memory with its original
// size/wdata (SPI is the single source of truth; no dirty bits, no writeback). A
// store hit also updates its cached line (read-modify-write, whole-line write).
// DCACHE_WRITE_POLICY selects only the store-*miss* behavior:
//   "WRITETHROUGH"  (default) no-write-allocate — a store miss bypasses the cache.
//   "WRITEALLOCATE"           a store miss fills the line, merges the store into
//                             it, then posts to memory.
//
// The cache stores full words; the §5.1 bus is LSB-aligned sub-word, so the D$
// reproduces the controller's lane behavior (load extract = word >> addr[1:0]*8;
// store merge = read-modify-write of the addressed bytes).
//
// DCACHE_SIZE = 0 (default) makes this a pure pass-through with zero flops.
// Tag/valid/data live in the shared cache_mem.v storage submodule, whose
// technology is chosen by DCACHE_MEM_TECH (§3, captured in SYS_ID §6).
//
// See docs/microarchitecture/dcache.md (refines docs/architecture.md §5.4, §5.1,
// §4.5, §4.1, §3, §6, §8). Shared machinery is kept consistent with icache.v.

`default_nettype none

module dcache #(
    parameter integer DCACHE_SIZE        = 0,   // 0/32/64/128/256 bytes; 0 = bypass
    parameter integer CACHE_WAYS         = 1,   // 1 | 2
    parameter integer CACHE_BLOCK        = 4,   // 4 | 8 bytes
    parameter         DCACHE_WRITE_POLICY = "WRITETHROUGH", // store-miss policy
    parameter integer DCACHE_MEM_TECH    = 0    // 0=FLIPFLOP,1=IHP_SRAM,2=ALTERA
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Upstream slave port (from lsq) — §5.1 ----
    input  wire        req_valid,
    output wire        req_ready,
    input  wire [31:0] req_addr,
    input  wire        req_we,         // 1 = store (live)
    input  wire [1:0]  req_size,       // 00=B, 01=H, 10=W (live)
    input  wire [31:0] req_wdata,      // LSB-aligned store data (live)
    output wire        rsp_valid,      // load data valid / write complete
    output wire [31:0] rsp_rdata,      // LSB-aligned load data (loads only)
    input  wire        abort,          // LSQ burst tear-down (d_abort upstream)

    // ---- Downstream master port (to bus_arbiter d_*) — §5.1 ----
    output wire        d_req_valid,
    input  wire        d_req_ready,
    output wire [31:0] d_req_addr,
    output wire        d_req_we,       // 1 = store post (write-through)
    output wire [1:0]  d_req_size,     // word for fills; cur_size for store posts
    output wire [31:0] d_req_wdata,    // store data for posts; 0 for fills
    input  wire        d_rsp_valid,
    input  wire [31:0] d_rsp_rdata,
    output wire        d_req_atomic,   // 1 = non-final beat of an atomic fill group
    output wire        d_abort         // held-burst tear-down (gated off during fill)
);

    generate
    if (DCACHE_SIZE == 0) begin : g_bypass
        // ---------------------------------------------------------------------
        // Bypass: wire the upstream port straight through to the arbiter. Zero
        // flops, identical core-side contract as a cache-less build (§5.4). The
        // store signals pass through too.
        // ---------------------------------------------------------------------
        assign d_req_valid  = req_valid;
        assign d_req_addr   = req_addr;
        assign d_req_we     = req_we;
        assign d_req_size   = req_size;
        assign d_req_wdata  = req_wdata;
        assign d_req_atomic = 1'b0;
        assign d_abort      = abort;

        assign req_ready    = d_req_ready;
        assign rsp_valid    = d_rsp_valid;
        assign rsp_rdata    = d_rsp_rdata;

        wire _unused = &{1'b0, clk, rst_n};

    end else begin : g_cache
        // ---------------------------------------------------------------------
        // Geometry (§5.4) — identical to icache.v. SETS is a power of two for the
        // legal parameter combinations; all combinations yield SETS >= 2.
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

        localparam integer SETS           = DCACHE_SIZE / (CACHE_WAYS * CACHE_BLOCK);
        localparam integer WORDS_PER_LINE = CACHE_BLOCK / 4;              // 1 | 2
        localparam integer OFFW           = clog2(CACHE_BLOCK);           // 2 | 3
        localparam integer IDXW           = clog2(SETS);
        localparam integer TAGW           = 32 - OFFW - IDXW;
        localparam integer LINEW          = WORDS_PER_LINE * 32;
        localparam         LAST_BEAT      = WORDS_PER_LINE - 1;           // 0 | 1
        localparam [31:0]  BLK_MASK       = ~((32'd1 << OFFW) - 32'd1);   // clears block offset

        // Store-miss allocate policy (§5.4). Compared once at elaboration.
        localparam WRITE_ALLOCATE = (DCACHE_WRITE_POLICY == "WRITEALLOCATE");

        // FSM states. S_STORE / S_STORE_RSP are the D$ additions over icache.v.
        localparam [2:0] S_IDLE      = 3'd0,
                         S_HIT       = 3'd1,
                         S_FILL_REQ  = 3'd2,
                         S_FILL_RSP  = 3'd3,
                         S_MISS_RESP = 3'd4,
                         S_STORE     = 3'd5,
                         S_STORE_RSP = 3'd6;

        // ---------------------------------------------------------------------
        // State.
        // ---------------------------------------------------------------------
        reg  [2:0]  state;
        reg  [31:0] cur_addr;         // latched request address (stable during fill)
        reg         cur_we;           // latched request we (load vs store)
        reg  [1:0]  cur_size;         // latched request size (for the memory post)
        reg  [31:0] cur_wdata;        // latched store data (for post + merge)
        reg  [31:0] hit_word;         // latched, extracted load-hit data
        reg         victim_r;         // way being filled (0 for direct-mapped)
        reg         beat;             // fill beat index (0..LAST_BEAT)
        reg  [31:0] fill_buf [0:WORDS_PER_LINE-1];

        integer bi;

        // ---------------------------------------------------------------------
        // Address fields of the *incoming* request (sampled at accept) and of the
        // *latched* request (for fill/commit/store).
        // ---------------------------------------------------------------------
        wire [IDXW-1:0] req_index = req_addr[OFFW +: IDXW];
        wire [TAGW-1:0] req_tag   = req_addr[31 -: TAGW];
        wire [IDXW-1:0] cur_index = cur_addr[OFFW +: IDXW];
        wire [TAGW-1:0] cur_tag   = cur_addr[31 -: TAGW];

        // ---------------------------------------------------------------------
        // Per-way storage (cache_mem): read all ways at the request index in
        // parallel (async), write only the touched way at commit / store-hit.
        // ---------------------------------------------------------------------
        wire [CACHE_WAYS*TAGW-1:0]  tag_rd_flat;
        wire [CACHE_WAYS-1:0]       valid_rd_flat;
        wire [CACHE_WAYS*LINEW-1:0] data_rd_flat;
        wire [CACHE_WAYS-1:0]       way_hit_flat;
        wire [CACHE_WAYS-1:0]       cache_we;

        // ---------------------------------------------------------------------
        // Accept + hit detect (combinational, valid in S_IDLE at accept).
        // ---------------------------------------------------------------------
        wire accept = (state == S_IDLE) && req_valid;   // req_ready is 1 only in S_IDLE

        wire hit     = |way_hit_flat;
        wire hit_way = (CACHE_WAYS == 2) ? way_hit_flat[CACHE_WAYS-1] : 1'b0;

        wire [LINEW-1:0] hit_line = data_rd_flat[hit_way*LINEW +: LINEW];
        wire             req_wsel = (WORDS_PER_LINE == 2) ? req_addr[2] : 1'b0;
        wire [31:0]      hit_wword = hit_line[req_wsel*32 +: 32];      // hit word (pre-extract)

        // Store-hit this accept: update the cached line (RMW) at this edge.
        wire store_hit_accept = accept && req_we && hit;

        // ---------------------------------------------------------------------
        // Sub-word lanes (§4.1 / §5.1 LSB-aligned) — the transform the I$ lacks.
        // ---------------------------------------------------------------------
        // Load extract: place the addressed byte/half in the low lane and zero
        // the unused upper lanes — matching spi_mem_ctrl's rsp_rdata exactly
        // (§5.1: "LSB-aligned, unused upper lanes = 0"; the LSU then extends).
        function [31:0] extract;
            input [31:0] word;
            input [1:0]  ba;             // byte address within the word
            input [1:0]  size;           // 00=B, 01=H, 10=W
            reg   [31:0] shifted;
            reg   [31:0] mask;
            begin
                shifted = word >> ({3'd0, ba} << 3);   // >> (ba*8)
                mask    = (size == 2'b00) ? 32'h0000_00FF :
                          (size == 2'b01) ? 32'h0000_FFFF : 32'hFFFF_FFFF;
                extract = shifted & mask;
            end
        endfunction

        // Store byte-enable: 1 bit per byte lane of the word, from size + addr.
        function [3:0] bsel;
            input [1:0] size;
            input [1:0] ba;
            reg   [3:0] base;
            begin
                base = (size == 2'b00) ? 4'b0001 :       // B
                       (size == 2'b01) ? 4'b0011 :       // H
                                         4'b1111;        // W
                bsel = base << ba;
            end
        endfunction

        // Merge store data into a word: overwrite only the enabled byte lanes.
        function [31:0] merge_word;
            input [31:0] oldw;
            input [31:0] wdata;          // LSB-aligned store data
            input [1:0]  size;
            input [1:0]  ba;
            reg   [3:0]  be;
            reg   [31:0] shifted;
            reg   [31:0] bmask;
            begin
                be      = bsel(size, ba);
                shifted = wdata << ({3'd0, ba} << 3);    // << (ba*8)
                bmask   = {{8{be[3]}}, {8{be[2]}}, {8{be[1]}}, {8{be[0]}}};
                merge_word = (oldw & ~bmask) | (shifted & bmask);
            end
        endfunction

        // ---------------------------------------------------------------------
        // Fill commit (last beat's response has arrived) and the whole-line write
        // data. For a write-allocate store, the store bytes are merged into the
        // addressed word so the line is written once, already updated.
        // ---------------------------------------------------------------------
        wire fill_commit = (state == S_FILL_RSP) && d_rsp_valid && (beat == LAST_BEAT);

        wire cur_wsel = (WORDS_PER_LINE == 2) ? cur_addr[2] : 1'b0;

        // Filled line: registered fill_buf words with the live beat's word taken
        // from the response (avoids a one-cycle delay).
        reg [LINEW-1:0] filled_line;
        always @(*) begin
            for (bi = 0; bi < WORDS_PER_LINE; bi = bi + 1)
                filled_line[bi*32 +: 32] = fill_buf[bi];
            filled_line[beat*32 +: 32] = d_rsp_rdata;
        end

        // Commit line for a fill: merge the store into the addressed word when the
        // fill was triggered by a write-allocate store.
        reg [LINEW-1:0] fill_commit_line;
        always @(*) begin
            fill_commit_line = filled_line;
            if (cur_we)
                fill_commit_line[cur_wsel*32 +: 32] =
                    merge_word(filled_line[cur_wsel*32 +: 32], cur_wdata, cur_size, cur_addr[1:0]);
        end

        // Commit line for a store hit: RMW of the current cached word.
        wire [31:0] hit_merged = merge_word(hit_wword, req_wdata, req_size, req_addr[1:0]);
        reg [LINEW-1:0] store_hit_line;
        always @(*) begin
            store_hit_line = hit_line;
            store_hit_line[req_wsel*32 +: 32] = hit_merged;
        end

        // Written word: which way and what data, muxed by the write cause.
        wire [IDXW-1:0]  write_index = store_hit_accept ? req_index : cur_index;
        wire [TAGW-1:0]  write_tag   = store_hit_accept ? req_tag   : cur_tag;
        wire [LINEW-1:0] write_line  = store_hit_accept ? store_hit_line : fill_commit_line;

        genvar w;
        for (w = 0; w < CACHE_WAYS; w = w + 1) begin : g_way
            cache_mem #(.WIDTH(TAGW), .DEPTH(SETS), .MEM_TECH(DCACHE_MEM_TECH),
                        .CLEAR_ON_RESET(0), .ADDR_W(IDXW)) u_tag (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(tag_rd_flat[w*TAGW +: TAGW]),
                .we(cache_we[w]), .waddr(write_index), .wdata(write_tag)
            );
            cache_mem #(.WIDTH(LINEW), .DEPTH(SETS), .MEM_TECH(DCACHE_MEM_TECH),
                        .CLEAR_ON_RESET(0), .ADDR_W(IDXW)) u_data (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(data_rd_flat[w*LINEW +: LINEW]),
                .we(cache_we[w]), .waddr(write_index), .wdata(write_line)
            );
            cache_mem #(.WIDTH(1), .DEPTH(SETS), .MEM_TECH(DCACHE_MEM_TECH),
                        .CLEAR_ON_RESET(1), .ADDR_W(IDXW)) u_valid (
                .clk(clk), .rst_n(rst_n),
                .raddr(req_index), .rdata(valid_rd_flat[w]),
                .we(cache_we[w]), .waddr(write_index), .wdata(1'b1)
            );

            assign way_hit_flat[w] =
                valid_rd_flat[w] && (tag_rd_flat[w*TAGW +: TAGW] == req_tag);

            // A way is written by a fill commit (to the victim) or by a store hit
            // (to the hit way). Both are one-cycle pulses.
            assign cache_we[w] = (fill_commit      && (victim_r == w[0])) ||
                                 (store_hit_accept && (hit_way  == w[0]));
        end

        // ---------------------------------------------------------------------
        // Load response words (extracted to the low lane).
        // ---------------------------------------------------------------------
        wire [31:0] hit_word_c  = extract(hit_wword, req_addr[1:0], req_size);
        wire [31:0] miss_word_c = extract(fill_buf[cur_wsel], cur_addr[1:0], cur_size);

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
            wire load_hit_accept = accept && !req_we && hit;
            always @(posedge clk) begin
                if (load_hit_accept)  lru_mem[req_index] <= ~hit_way;
                if (store_hit_accept) lru_mem[req_index] <= ~hit_way;
                if (fill_commit)      lru_mem[cur_index] <= ~victim_r;
            end
        end else begin : g_dm
            assign victim_way = 1'b0;  // direct-mapped: no replacement state
        end

        // ---------------------------------------------------------------------
        // Upstream/downstream combinational outputs.
        // ---------------------------------------------------------------------
        assign req_ready = (state == S_IDLE);
        // A store's "write complete" pulse must coincide with the writethrough
        // actually finishing (downstream d_rsp_valid), not merely with S_STORE_RSP
        // being entered — otherwise the LSQ drains (and `halted` asserts) while
        // the last SPI write is still in flight (§2.2, §5.1 one-cycle pulse).
        assign rsp_valid = (state == S_HIT) || (state == S_MISS_RESP) ||
                           ((state == S_STORE_RSP) && d_rsp_valid);
        assign rsp_rdata = (state == S_HIT) ? hit_word : miss_word_c;

        // Fill address = line base + this beat's word offset.
        wire [31:0] cur_line_base = cur_addr & BLK_MASK;
        wire [31:0] fill_addr     = cur_line_base | (beat ? 32'd4 : 32'd0);

        // Downstream request: a fill read (S_FILL_REQ) or a store post (S_STORE).
        assign d_req_valid  = (state == S_FILL_REQ) || (state == S_STORE);
        assign d_req_we     = (state == S_STORE);
        assign d_req_addr   = (state == S_STORE) ? cur_addr  : fill_addr;
        assign d_req_size   = (state == S_STORE) ? cur_size  : 2'b10;   // word for fills
        assign d_req_wdata  = (state == S_STORE) ? cur_wdata : 32'b0;
        assign d_req_atomic = (state == S_FILL_REQ) && (beat != LAST_BEAT);

        // Abort tears down only a *held/idle* burst — never an in-flight fill,
        // which would break the arbiter's pinned grant and the burst's CS run. A
        // store post is an ordinary single access, so abort may pass during it.
        wire fill_active = (state == S_FILL_REQ) || (state == S_FILL_RSP);
        assign d_abort    = abort && !fill_active;

        // ---------------------------------------------------------------------
        // Sequential FSM. Exactly one upstream response per accepted request
        // (load data in S_HIT/S_MISS_RESP, write-complete in S_STORE_RSP).
        // ---------------------------------------------------------------------
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                state     <= S_IDLE;
                cur_addr  <= 32'b0;
                cur_we    <= 1'b0;
                cur_size  <= 2'b0;
                cur_wdata <= 32'b0;
                hit_word  <= 32'b0;
                victim_r  <= 1'b0;
                beat      <= 1'b0;
                for (bi = 0; bi < WORDS_PER_LINE; bi = bi + 1)
                    fill_buf[bi] <= 32'b0;
            end else begin
                case (state)
                    S_IDLE: begin
                        if (accept) begin
                            cur_addr  <= req_addr;
                            cur_we    <= req_we;
                            cur_size  <= req_size;
                            cur_wdata <= req_wdata;
                            if (!req_we && hit) begin
                                // Load hit.
                                hit_word <= hit_word_c;
                                state    <= S_HIT;
                            end else if (!req_we && !hit) begin
                                // Load miss → fill then respond.
                                victim_r <= victim_way;
                                beat     <= 1'b0;
                                state    <= S_FILL_REQ;
                            end else if (req_we && hit) begin
                                // Store hit: line updated this edge (cache_we),
                                // then post to memory.
                                state <= S_STORE;
                            end else begin
                                // Store miss.
                                if (WRITE_ALLOCATE) begin
                                    victim_r <= victim_way;
                                    beat     <= 1'b0;
                                    state    <= S_FILL_REQ;
                                end else begin
                                    state <= S_STORE;   // no-write-allocate
                                end
                            end
                        end
                    end

                    S_HIT: state <= S_IDLE;

                    S_FILL_REQ: begin
                        if (d_req_ready)
                            state <= S_FILL_RSP;
                    end

                    S_FILL_RSP: begin
                        if (d_rsp_valid) begin
                            fill_buf[beat] <= d_rsp_rdata;
                            if (beat == LAST_BEAT) begin
                                // Line committed via cache_we this edge.
                                state <= cur_we ? S_STORE : S_MISS_RESP;
                            end else begin
                                beat  <= beat + 1'b1;
                                state <= S_FILL_REQ;
                            end
                        end
                    end

                    S_MISS_RESP: state <= S_IDLE;

                    S_STORE: begin
                        if (d_req_ready)
                            state <= S_STORE_RSP;
                    end

                    S_STORE_RSP: begin
                        if (d_rsp_valid)
                            state <= S_IDLE;
                    end

                    default: state <= S_IDLE;
                endcase
            end
        end

    end
    endgenerate

endmodule

`default_nettype wire
