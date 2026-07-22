// lsq.v — load/store queue: posted stores + RAW store->load forwarding + in-order drain.
//
// Data-side counterpart of prefetch.v and the sole owner of the data bus port
// (§4.5). It decouples the core from SPI data latency by *posting* stores into a
// FIFO (the core continues; the store reaches memory when it hits the head),
// performs RAW store->load forwarding, and drains every access to the §5.1 bus
// STRICTLY in enqueue order.
//
//   core(MEM) <-> lsu <->  lsq  - [D$] - bus_arbiter(d_*) - spi_mem_ctrl - SPI
//                          \--------------- (peripheral demux) -- periph bus
//
// Key refinements of §4.5 (see docs/microarchitecture/lsq.md):
//   1. The FIFO holds posted STORES only. Loads block the core in MEM (lsu.md),
//      so at most one load is ever in flight and it is always the youngest
//      access -> a load never needs a FIFO slot or a destination tag; it is
//      resolved against the queue of older stores.
//   2. The D$ is a downstream INLINE TRANSPARENT block: hit/fill/hit-update
//      happen on the requests this module issues. Because the queue drains in
//      order and a load's bus access only fires once the store FIFO is empty,
//      "D$ never consulted while an older store is queued" holds for free. So
//      lsq.v has no D$ port and ties d_req_atomic = 0 (atomic fills are the D$'s
//      concern).
//   3. Peripheral routing is downstream. The LSQ is region-aware (addr[31:30])
//      only to (a) NEVER forward peripheral/reserved loads — MMIO read side
//      effects (§6) must reach the device, never observe queued store data —
//      and (b) assert d_abort (fetch-burst tear-down) only for memory-region
//      requests, since peripheral accesses never touch SPI.
//   4. Forwarding: the youngest byte-overlapping store decides — full cover
//      (exact addr equality AND store size >= load size) forwards; a partial
//      overlap, or no overlap, stalls the load to the drain point.
//   5. LSQ_DEPTH = 0 -> storage-free blocking pass-through (g_passthrough).
//
// See docs/microarchitecture/lsq.md (refines docs/architecture.md
// §4.5, §4.1, §5.1, §5.4, §2.2, §8).

`default_nettype none

module lsq #(
    parameter integer LSQ_DEPTH   = 2,   // 0, 2, 4, 8 (0 = blocking pass-through)
    parameter integer LSQ_FORWARD = 1    // 1 = store->load forwarding (ignored at depth 0)
) (
    input  wire        clk,
    input  wire        rst_n,            // async active-low

    // ---- Enqueue (from LSU, §4.1) ----
    input  wire        enq_valid,        // a legal access wants to enqueue (store) / issue (load)
    input  wire        enq_we,           // 1 = store, 0 = load
    input  wire [1:0]  enq_size,         // 00=B 01=H 10=W
    input  wire [31:0] enq_addr,         // byte address
    input  wire [31:0] enq_wdata,        // LSB-aligned store data
    output wire        enq_ready,        // FIFO has room for a store (= not full)

    // ---- Load response (to LSU, §4.1) ----
    output wire        load_resp_valid,  // load data available (forward hit or bus read done)
    output wire [31:0] load_resp_rdata,  // LSB-aligned raw bytes (LSU sign/zero-extends)

    // ---- Core control / status ----
    input  wire        halt,             // entering HALTED (§2.2): stop accepting, keep draining
    output wire        lsq_busy,         // queue non-empty / access in flight -> dbg_lsq_busy
    output wire        load_pending,     // a load is waiting -> dbg_mem_stall
    output wire        drained,          // empty and nothing outstanding -> gates HALTED (§2.2)

    // ---- §5.1 data-master (to D$ / arbiter d_* port) ----
    output wire        d_req_valid,
    input  wire        d_req_ready,
    output wire [31:0] d_req_addr,
    output wire        d_req_we,
    output wire [1:0]  d_req_size,
    output wire [31:0] d_req_wdata,
    output wire        d_req_atomic,     // tied 0 (atomic fill groups are the D$'s concern)
    output wire        d_abort,          // burst tear-down; memory-region requests only
    input  wire        d_rsp_valid,      // one-cycle pulse: read data valid / write complete
    input  wire [31:0] d_rsp_rdata
);

    localparam [1:0] REGION_PERIPH_MSB = 1'b1;  // addr[31]==1 -> peripheral/reserved (no forward)

    assign d_req_atomic = 1'b0;                 // this module never issues atomic fill groups

    // =====================================================================
    // LSQ_DEPTH == 0: storage-free blocking pass-through.
    // Every access drives the bus directly and blocks the core until its
    // response. A store's enq_ready and a load's load_resp_valid pulse only on
    // completion. Lower area than a 1-entry ring; the original one-outstanding
    // behavior (§4.5).
    // =====================================================================
    generate
    if (LSQ_DEPTH == 0) begin : g_passthrough

        reg outstanding;       // a request is accepted, awaiting its response
        reg outstanding_we;    // the in-flight access is a store

        wire access = enq_valid;               // load or store presented (LSU gated faults)

        assign d_req_valid = access && !outstanding;
        assign d_req_we    = enq_we;
        assign d_req_addr  = enq_addr;
        assign d_req_size  = enq_size;
        assign d_req_wdata = enq_wdata;
        assign d_abort     = d_req_valid && (enq_addr[31] != REGION_PERIPH_MSB); // memory only

        wire accept = d_req_valid && d_req_ready;

        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                outstanding    <= 1'b0;
                outstanding_we <= 1'b0;
            end else begin
                if (accept) begin
                    outstanding    <= 1'b1;
                    outstanding_we <= enq_we;
                end else if (d_rsp_valid) begin
                    outstanding    <= 1'b0;
                end
            end
        end

        // Completion: a store frees the core via enq_ready, a load via load_resp_valid.
        assign enq_ready       = d_rsp_valid &&  outstanding_we;
        assign load_resp_valid = d_rsp_valid && !outstanding_we;
        assign load_resp_rdata = d_rsp_rdata;

        assign lsq_busy        = outstanding;
        assign load_pending    = access && !enq_we && !load_resp_valid;
        assign drained         = !outstanding && !access;

    // =====================================================================
    // LSQ_DEPTH > 0: posting store FIFO + optional forwarding + in-order drain.
    // =====================================================================
    end else begin : g_queue

        localparam integer CAP = LSQ_DEPTH;

        function integer clog2;
            input integer value;
            integer i;
            begin
                clog2 = 0;
                for (i = value - 1; i > 0; i = i >> 1)
                    clog2 = clog2 + 1;
            end
        endfunction

        localparam integer PW = clog2(CAP);        // ring-pointer width (CAP >= 2)
        localparam integer CW = clog2(CAP + 1);    // count width (0..CAP)
        localparam [PW-1:0] LAST = CAP - 1;        // top ring index (wrap point)

        // ---- Store FIFO state (all entries are stores) ----
        reg [31:0]   s_addr  [0:CAP-1];
        reg [1:0]    s_size  [0:CAP-1];
        reg [31:0]   s_wdata [0:CAP-1];
        reg [PW-1:0] head, tail;                   // ring indices
        reg [CW-1:0] count;                        // occupancy (0..CAP)

        reg outstanding;                           // a bus request accepted, awaiting response
        reg outstanding_load;                      // the in-flight request is a load

        wire pending_load = enq_valid && !enq_we;  // a load is presented (core blocked on it)
        wire load_is_mem  = (enq_addr[31] != REGION_PERIPH_MSB); // §5.1: forward memory region only

        // ---------------------------------------------------------------
        // Store->load forwarding: youngest byte-overlapping store decides.
        // Scan occupied entries youngest->oldest; the first that overlaps the
        // load's byte range is decisive — full cover forwards, partial overlap
        // stalls. Gated to memory-region loads by load_is_mem below.
        // ---------------------------------------------------------------
        wire        forward_hit;
        wire [31:0] forward_data;

        if (LSQ_FORWARD != 0) begin : g_fwd
            reg        fh;
            reg [31:0] fd;
            reg        found;
            integer    j, ii;
            reg [31:0] lbytes, sbytes;
            reg        overlap, covers;
            always @(*) begin
                found  = 1'b0;
                fh     = 1'b0;
                fd     = 32'b0;
                lbytes = 32'd1 << enq_size;                       // load byte count
                for (j = 0; j < CAP; j = j + 1) begin
                    ii     = (tail + CAP - 1 - j) % CAP;          // j=0 -> youngest occupied
                    sbytes = 32'd1 << s_size[ii];                 // store byte count
                    // byte ranges intersect?
                    overlap = (s_addr[ii] < (enq_addr + lbytes))
                           && (enq_addr   < (s_addr[ii] + sbytes));
                    // exact address equality AND store no narrower than the load
                    covers  = (s_addr[ii] == enq_addr) && (s_size[ii] >= enq_size);
                    if (!found && (j < count) && overlap) begin
                        found = 1'b1;                             // first (youngest) overlap wins
                        fh    = covers;                           // covers -> forward, partial -> stall
                        fd    = s_wdata[ii];
                    end
                end
            end
            assign forward_hit  = fh;
            assign forward_data = fd;
        end else begin : g_nofwd
            assign forward_hit  = 1'b0;
            assign forward_data = 32'b0;
        end

        wire forward_deliver = pending_load && load_is_mem && forward_hit;

        // ---------------------------------------------------------------
        // Bus request (combinational). Stores drain in order; a missed load
        // issues only once the store FIFO is empty (in-order, single-outstanding).
        // ---------------------------------------------------------------
        wire drain_store = (count != 0)  && !outstanding;                   // head store -> bus
        wire load_miss   = pending_load && !forward_deliver
                                        && (count == 0) && !outstanding;    // load -> bus after drain

        assign d_req_valid = drain_store || load_miss;
        assign d_req_we    = drain_store;                                   // 1 store, 0 load
        assign d_req_addr  = drain_store ? s_addr[head]  : enq_addr;
        assign d_req_size  = drain_store ? s_size[head]  : enq_size;
        assign d_req_wdata = drain_store ? s_wdata[head] : 32'b0;
        assign d_abort     = d_req_valid && (d_req_addr[31] != REGION_PERIPH_MSB); // memory only

        // Enqueue a store when there is room and we are not halting.
        assign enq_ready = (count < CAP) && !halt;

        wire accept         = d_req_valid && d_req_ready;
        wire do_enq         = enq_valid && enq_we && enq_ready;            // post a store
        wire store_inflight = outstanding && !outstanding_load;
        wire do_pop         = d_rsp_valid && store_inflight;              // a store's write completed

        // ---------------------------------------------------------------
        // Load response: forward hit (immediate, no bus) or a completed bus read.
        // ---------------------------------------------------------------
        assign load_resp_valid = forward_deliver || (d_rsp_valid && outstanding_load);
        assign load_resp_rdata = forward_deliver ? forward_data : d_rsp_rdata;

        // ---------------------------------------------------------------
        // Status.
        // ---------------------------------------------------------------
        assign lsq_busy     = (count != 0);
        assign load_pending = pending_load && !load_resp_valid;
        assign drained      = (count == 0) && !outstanding && !pending_load;

        // ---------------------------------------------------------------
        // Sequential update.
        // ---------------------------------------------------------------
        integer k;
        always @(posedge clk or negedge rst_n) begin
            if (!rst_n) begin
                head             <= {PW{1'b0}};
                tail             <= {PW{1'b0}};
                count            <= {CW{1'b0}};
                outstanding      <= 1'b0;
                outstanding_load <= 1'b0;
                for (k = 0; k < CAP; k = k + 1) begin
                    s_addr[k]  <= 32'b0;
                    s_size[k]  <= 2'b0;
                    s_wdata[k] <= 32'b0;
                end
            end else begin
                // Post a store into the FIFO tail.
                if (do_enq) begin
                    s_addr[tail]  <= enq_addr;
                    s_size[tail]  <= enq_size;
                    s_wdata[tail] <= enq_wdata;
                    tail          <= (tail == LAST) ? {PW{1'b0}} : tail + 1'b1;
                end

                // Pop the drained store from the head.
                if (do_pop)
                    head <= (head == LAST) ? {PW{1'b0}} : head + 1'b1;

                // Occupancy.
                case ({do_enq, do_pop})
                    2'b10:   count <= count + 1'b1;   // posted only
                    2'b01:   count <= count - 1'b1;   // popped only
                    default: count <= count;          // both or neither
                endcase

                // Single-outstanding bus tracking (d_req_valid is gated by !outstanding,
                // so accept and the clearing response never coincide).
                if (accept) begin
                    outstanding      <= 1'b1;
                    outstanding_load <= load_miss;    // == !d_req_we
                end else if (d_rsp_valid) begin
                    outstanding      <= 1'b0;
                end
            end
        end

    end
    endgenerate

endmodule

`default_nettype wire
