// cache_mem.v — generic cache storage primitive (tags / valid / data).
//
// A single-read / single-write storage array, parameterized in WIDTH, DEPTH and
// storage TECHNOLOGY, so a cache's tag/valid/data arrays are not hard-wired as
// flip-flops. Shared by icache.v and (later) dcache.v. The read port is
// asynchronous (combinational) for the FLIPFLOP technology, matching the 1-cycle
// cache-hit path (§5.4).
//
// MEM_TECH selects the realization (§3, §5.4):
//   0 = FLIPFLOP  generic flip-flops (ASIC-neutral; the only tech realized in v1)
//   1 = IHP_SRAM  TinyTapeout IHP sg13g2 SRAM macro          (reserved, $fatal)
//   2 = ALTERA    Altera/Intel FPGA block RAM                (reserved, $fatal)
// The list may grow. Selecting an unimplemented tech halts elaboration rather
// than silently substituting flops; those techs also imply synchronous reads
// and so need an extra cache lookup stage (future work).
//
// CLEAR_ON_RESET=1 gives an async-reset mass clear of every entry — used only by
// the 1-bit valid arrays, which must come up cold (§5.4). Tag/data arrays leave
// it 0 (no reset routing; contents are don't-care while invalid).
//
// The index ports are a fixed ADDR_W wide (default 16, far above any v1 SETS);
// the parent connects its narrower set index, which Verilog zero-extends.
//
// See docs/microarchitecture/icache.md (refines docs/architecture.md §5.4, §3).

`default_nettype none

module cache_mem #(
    parameter integer WIDTH          = 32,   // bits per entry
    parameter integer DEPTH          = 16,   // number of entries (= SETS)
    parameter integer MEM_TECH       = 0,    // 0=FLIPFLOP, 1=IHP_SRAM, 2=ALTERA
    parameter         CLEAR_ON_RESET = 0,    // 1 => async reset clears all entries
    parameter integer ADDR_W         = 16    // index port width (parent zero-extends)
) (
    input  wire                clk,
    input  wire                rst_n,      // async active-low
    input  wire [ADDR_W-1:0]   raddr,      // read index
    output wire [WIDTH-1:0]    rdata,      // async (combinational) read data
    input  wire                we,         // sync write enable
    input  wire [ADDR_W-1:0]   waddr,      // write index
    input  wire [WIDTH-1:0]    wdata       // write data
);

    // Technology codes (§3, §5.4).
    localparam integer TECH_FLIPFLOP = 0;
    localparam integer TECH_IHP_SRAM = 1;
    localparam integer TECH_ALTERA   = 2;

    generate
        if (MEM_TECH == TECH_FLIPFLOP) begin : g_ff
            // ---- Flip-flop array: async read, sync write, optional mass clear ----
            reg [WIDTH-1:0] mem [0:DEPTH-1];
            integer k;

            if (CLEAR_ON_RESET) begin : g_clr
                always @(posedge clk or negedge rst_n) begin
                    if (!rst_n) begin
                        for (k = 0; k < DEPTH; k = k + 1)
                            mem[k] <= {WIDTH{1'b0}};
                    end else if (we) begin
                        mem[waddr] <= wdata;
                    end
                end
            end else begin : g_noclr
                always @(posedge clk) begin
                    if (we)
                        mem[waddr] <= wdata;
                end
            end

            assign rdata = mem[raddr];

        end else begin : g_unimpl
            // ---- Reserved technologies: not realized in v1 (§5.4) ----
            // Halt elaboration rather than silently substituting flops.
            initial begin
                $display("cache_mem: MEM_TECH=%0d not yet implemented (only FLIPFLOP=0)", MEM_TECH);
                $fatal;
            end
            assign rdata = {WIDTH{1'b0}};
        end
    endgenerate

endmodule

`default_nettype wire
