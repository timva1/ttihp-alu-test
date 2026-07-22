// prefetch.v — sequential prefetch unit (fetch PC + FIFO + burst sequencing).
//
// Sole owner of the instruction bus port (§4.1). It turns the core's "give me
// the next instruction" into sequential word reads on the §5.1 internal bus,
// relying on spi_mem_ctrl's automatic burst continuation (§5.2: consecutive
// same-master reads cost 32 SPI clocks instead of 64) to amortize the
// command+address overhead, and hides fetch latency behind execution via a
// small FIFO. Downstream it drives the arbiter's instruction (i_*) port; when an
// I$ is present (ICACHE_SIZE > 0) it connects through it instead.
//
// The bus is single-outstanding (§5.1): at most one request is in flight. The
// protocol has no cancel, so a redirect that arrives with a request outstanding
// waits for that word's response and *discards* it (the `stale` flag) — the
// stale word never enters the FIFO and never affects instr_pc (§4.4).
//
// See docs/microarchitecture/prefetch.md (refines docs/architecture.md
// §4.1, §4.4, §5.1, §5.2, §5.3, §8).

`default_nettype none

module prefetch #(
    parameter integer PREFETCH_DEPTH = 2,               // 0, 2, 4, 8
    parameter [31:0]  RESET_PC       = 32'h0000_0000    // reset fetch vector (§5.3)
) (
    input  wire        clk,
    input  wire        rst_n,          // async active-low

    // ---- Core-facing (§4.4) ----
    output wire        instr_valid,    // FIFO non-empty: a word is available
    output wire [31:0] instr,          // head word
    output wire [31:0] instr_pc,       // head word's PC
    input  wire        instr_ready,    // core pops the head this cycle

    // ---- Redirect (taken branch / JAL / JALR) and halt ----
    input  wire        redirect_valid,
    input  wire [31:0] redirect_pc,
    input  wire        halt,

    // ---- Downstream §5.1 internal-bus master (to I$ / arbiter i_* port) ----
    output wire        req_valid,
    input  wire        req_ready,
    output wire [31:0] req_addr,
    output wire        req_we,         // tied 0 (instruction side is read-only)
    output wire [1:0]  req_size,       // tied 2'b10 (word)
    output wire [31:0] req_wdata,      // tied 0
    input  wire        rsp_valid,
    input  wire [31:0] rsp_rdata,
    output wire        abort           // -> arbiter i_abort (burst tear-down)
);

    // ---------------------------------------------------------------------
    // FIFO capacity. PREFETCH_DEPTH = 0 degenerates to a single staging
    // register (§4.4). CAP is a power of two for 2/4/8; the pointer width is
    // clamped to >= 1 so the CAP == 1 case is well-formed.
    // ---------------------------------------------------------------------
    localparam integer CAP = (PREFETCH_DEPTH == 0) ? 1 : PREFETCH_DEPTH;

    function integer clog2;
        input integer value;
        integer i;
        begin
            clog2 = 0;
            for (i = value - 1; i > 0; i = i >> 1)
                clog2 = clog2 + 1;
        end
    endfunction

    localparam integer PW = (CAP <= 1) ? 1 : clog2(CAP);   // ring-pointer width
    localparam integer CW = clog2(CAP + 1);                // count width (0..CAP)
    localparam [PW-1:0] LAST = CAP - 1;                     // top ring index (wrap point)

    // ---------------------------------------------------------------------
    // State.
    // ---------------------------------------------------------------------
    reg [31:0]    fifo [0:CAP-1];
    reg [PW-1:0]  head, tail;          // ring indices
    reg [CW-1:0]  count;               // occupancy (0..CAP)

    reg [31:0]    fetch_pc;            // PC of the next word to request
    reg [31:0]    head_pc;             // PC of the current head word

    reg           outstanding;         // a request is accepted, awaiting rsp
    reg           stale;               // discard the next rsp (redirected mid-flight)
    reg           abort_hold;          // hold `abort` until the new stream is re-issued

    // ---------------------------------------------------------------------
    // Core-facing outputs (combinational).
    // ---------------------------------------------------------------------
    assign instr_valid = (count != 0);
    assign instr       = fifo[head];
    assign instr_pc    = head_pc;

    // ---------------------------------------------------------------------
    // Bus request (combinational). Issue a sequential word read when the bus is
    // free, we are not halting/redirecting, there is room for the returning
    // word, and the fetch PC is still below the peripheral boundary (§4.4 —
    // fetch never speculatively touches peripheral/reserved regions).
    // ---------------------------------------------------------------------
    wire want_fetch = !outstanding
                   && !halt
                   && !redirect_valid
                   && (count < CAP)
                   && (fetch_pc[31] == 1'b0);

    assign req_valid = want_fetch;
    assign req_addr  = fetch_pc;
    assign req_we    = 1'b0;
    assign req_size  = 2'b10;          // word
    assign req_wdata = 32'b0;

    wire accept = req_valid && req_ready;

    // Tear down a held burst on halt, and from a redirect until the fresh stream
    // is re-issued (covers the idle-with-CS-held case, arbiter doc). Ordinary
    // backpressure (FIFO full / region stop) does *not* abort: the burst is held
    // in S_HOLD so a resumed fetch continues it at 32 SPI clocks.
    assign abort = halt || abort_hold;

    // Pop happens only when the core consumes the head and we are not flushing.
    wire pop = instr_valid && instr_ready && !redirect_valid;

    // A returning word is pushed unless it is being discarded (redirected).
    wire push = rsp_valid && !stale && !redirect_valid;

    // ---------------------------------------------------------------------
    // Sequential update. Precedence: redirect > rsp > accept > pop, resolved by
    // ordering the effects on each register within this single block.
    // ---------------------------------------------------------------------
    integer k;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            head        <= {PW{1'b0}};
            tail        <= {PW{1'b0}};
            count       <= {CW{1'b0}};
            fetch_pc    <= RESET_PC;
            head_pc     <= RESET_PC;
            outstanding <= 1'b0;
            stale       <= 1'b0;
            abort_hold  <= 1'b0;
            for (k = 0; k < CAP; k = k + 1)
                fifo[k] <= 32'b0;
        end else begin
            // --- Push a returning word into the FIFO tail ---
            if (push) begin
                fifo[tail] <= rsp_rdata;
                tail       <= (tail == LAST) ? {PW{1'b0}} : tail + 1'b1;
            end

            // --- outstanding: set on accept, clear on its response ---
            if (accept)
                outstanding <= 1'b1;
            else if (rsp_valid)
                outstanding <= 1'b0;

            // --- fetch_pc: advance on accept; a redirect reloads it ---
            if (redirect_valid)
                fetch_pc <= redirect_pc;
            else if (accept)
                fetch_pc <= fetch_pc + 32'd4;

            // --- head_pc: advance on pop; a redirect reloads it ---
            if (redirect_valid)
                head_pc <= redirect_pc;
            else if (pop)
                head_pc <= head_pc + 32'd4;

            // --- head pointer: advance on pop; a redirect flushes ---
            if (redirect_valid)
                head <= {PW{1'b0}};
            else if (pop)
                head <= (head == LAST) ? {PW{1'b0}} : head + 1'b1;

            // --- tail pointer / count: a redirect flushes (overrides push) ---
            if (redirect_valid) begin
                tail  <= {PW{1'b0}};
                count <= {CW{1'b0}};
            end else begin
                case ({push, pop})
                    2'b10:   count <= count + 1'b1;   // pushed only
                    2'b01:   count <= count - 1'b1;   // popped only
                    default: count <= count;          // both or neither
                endcase
            end

            // --- stale: a redirect while a word is in flight discards that word ---
            if (redirect_valid && outstanding && !rsp_valid)
                stale <= 1'b1;
            else if (rsp_valid)
                stale <= 1'b0;

            // --- abort_hold: raised by a redirect, cleared when re-issued ---
            if (redirect_valid)
                abort_hold <= 1'b1;
            else if (accept)
                abort_hold <= 1'b0;
        end
    end

endmodule

`default_nettype wire
