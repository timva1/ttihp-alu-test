// bus_arbiter.v — 2:1 fixed-priority arbiter for the SPI memory bus.
//
// The single point where the two SPI-bound masters contend for the one
// spi_mem_ctrl slave: the instruction master (prefetch, backed by the I$) and
// the data master (LSQ, backed by the D$). Fixed priority, DATA wins — loads
// and stores are on the program's critical path; prefetch is speculative and
// can re-burst. Peripheral/reserved accesses are routed away by address decode
// before the caches (§5.1), so the arbiter sees only code/data-region SPI
// accesses and needs no region decode (parameterless, MEM_CONFIG-agnostic).
//
// The bus is single-outstanding (§5.1), so the owner is only ever re-decided
// between an accepted request's response and the next accept — which makes
// §5.1's word-granularity preemption fall out for free: the in-flight word
// always completes and delivers its rsp before another master is served.
//
// See docs/microarchitecture/bus_arbiter.md (refines docs/architecture.md
// §5.1, §5.4, §8).

`default_nettype none

module bus_arbiter (
    input  wire        clk,
    input  wire        rst_n,        // async active-low

    // ---- Instruction master (from prefetch / I$) — §5.1 internal bus ----
    input  wire        i_req_valid,
    output wire        i_req_ready,
    input  wire [31:0] i_req_addr,
    input  wire        i_req_we,     // tied 0 upstream (I-side is read-only)
    input  wire [1:0]  i_req_size,
    input  wire [31:0] i_req_wdata,
    output wire        i_rsp_valid,
    output wire [31:0] i_rsp_rdata,
    input  wire        i_req_atomic, // 1 = non-final beat of an atomic fill group
    input  wire        i_abort,      // tear down my held burst (redirect / halt)

    // ---- Data master (from LSQ / D$) — §5.1 internal bus ----
    input  wire        d_req_valid,
    output wire        d_req_ready,
    input  wire [31:0] d_req_addr,
    input  wire        d_req_we,
    input  wire [1:0]  d_req_size,
    input  wire [31:0] d_req_wdata,
    output wire        d_rsp_valid,
    output wire [31:0] d_rsp_rdata,
    input  wire        d_req_atomic, // 1 = non-final beat of an atomic fill group
    input  wire        d_abort,

    // ---- Downstream master port to spi_mem_ctrl (§5.1 slave) ----
    output wire        req_valid,
    input  wire        req_ready,
    output wire [31:0] req_addr,
    output wire        req_we,
    output wire [1:0]  req_size,
    output wire [31:0] req_wdata,
    input  wire        rsp_valid,
    input  wire [31:0] rsp_rdata,
    output wire        burst_abort
);

    // Owner encoding.
    localparam INSTR = 1'b0;
    localparam DATA  = 1'b1;

    // Grant FSM state.
    reg       granted;   // current owner of the in-flight / just-completed request
    reg       busy;      // a request is accepted and awaiting rsp_valid
    reg       locked;    // last accepted beat was atomic -> grant pinned to granted

    // ---------------------------------------------------------------------
    // Owner select for this cycle (combinational). While busy the transaction
    // is in flight and the owner cannot change; while locked the grant is
    // pinned across an atomic fill group. Otherwise fixed priority: DATA wins.
    // ---------------------------------------------------------------------
    wire sel = (busy || locked) ? granted :
               d_req_valid       ? DATA    :
               i_req_valid       ? INSTR   : DATA;

    // ---------------------------------------------------------------------
    // Request forwarding: mux the selected master onto the slave port, and
    // steer req_ready back only to the selected master.
    // ---------------------------------------------------------------------
    assign req_valid = (sel == DATA) ? d_req_valid : i_req_valid;
    assign req_addr  = (sel == DATA) ? d_req_addr  : i_req_addr;
    assign req_we    = (sel == DATA) ? d_req_we    : i_req_we;
    assign req_size  = (sel == DATA) ? d_req_size  : i_req_size;
    assign req_wdata = (sel == DATA) ? d_req_wdata : i_req_wdata;

    assign i_req_ready = req_ready && (sel == INSTR);
    assign d_req_ready = req_ready && (sel == DATA);

    // ---------------------------------------------------------------------
    // Response routing: rsp_valid always follows the owner's accepted beat, so
    // steer it to `granted`; rsp_rdata is broadcast (only the valid side uses).
    // ---------------------------------------------------------------------
    assign i_rsp_valid = rsp_valid && (granted == INSTR);
    assign d_rsp_valid = rsp_valid && (granted == DATA);
    assign i_rsp_rdata = rsp_rdata;
    assign d_rsp_rdata = rsp_rdata;

    // ---------------------------------------------------------------------
    // Burst tear-down: forward only the current owner's abort, so an idle
    // master cannot disturb the active burst. Handover between masters needs
    // no explicit abort — spi_mem_ctrl self-breaks a held burst when the new
    // master presents its (discontinuous) request. This is needed for the
    // idle-with-CS-held case (e.g. halt with no follow-up request).
    // ---------------------------------------------------------------------
    assign burst_abort = (granted == INSTR) ? i_abort : d_abort;

    // ---------------------------------------------------------------------
    // Grant FSM update. On accept, take ownership and latch whether this beat
    // pins the grant (atomic = non-final fill beat). On rsp, drop busy; locked
    // persists so the pin survives into the next arbitration.
    // ---------------------------------------------------------------------
    wire accept   = req_valid && req_ready;
    wire sel_atom = (sel == DATA) ? d_req_atomic : i_req_atomic;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            granted <= INSTR;
            busy    <= 1'b0;
            locked  <= 1'b0;
        end else begin
            if (accept) begin
                granted <= sel;
                busy    <= 1'b1;
                locked  <= sel_atom;
            end
            if (rsp_valid) begin
                busy <= 1'b0;
            end
        end
    end

endmodule

`default_nettype wire
