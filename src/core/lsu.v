// lsu.v — load/store unit: subword lanes, alignment + region legality check.
//
// Data-side transform + legality checker between the core's MEM stage (both
// CORE_ARCH variants) and the load/store queue (§4.5):
//
//   core (MEM) <-> lsu <-> lsq - [D$] - bus_arbiter (d_*) - spi_mem_ctrl - SPI
//
// Deliberately minimal — the data-side analogue of the decoder. It does NOT own
// the bus, forward store->load, consult the D$, or route peripheral vs. memory
// (all LSQ's job). It only: checks alignment and region legality at issue time
// (halt causes, §2.2), formats the store for the LSQ enqueue port, extends the
// LSB-aligned bytes a load returns, and gates a faulting access out of the queue
// so the halt is precise (the violating access never enqueues).
//
// Purely combinational, no clock/reset (like decoder.v): loads block the core in
// MEM, so the in-flight load's size/unsigned are held stable by the core and fed
// back to the extender — the "register-side lane logic" lives in the core (§4.1).
//
// See docs/microarchitecture/lsu.md (refines docs/architecture.md §4.1, §4.5,
// §5.1, §2.2, §8).

`default_nettype none

module lsu #(
    parameter                ENABLE_SUBWORD = 1,            // 0: loads word-only, extender removed
    parameter                MEM_CONFIG     = "FLASH_RAM"   // "FLASH_RAM": code region is read-only
) (
    // ---- Core-facing (upstream, §4.1) ----
    input  wire        mem_en,          // core issues a data access this cycle (MEM state)
    input  wire        mem_write,       // 1 = store, 0 = load
    input  wire [1:0]  mem_size,        // 00=B 01=H 10=W (decoder mem_size)
    input  wire        mem_unsigned,    // zero-extend loads (decoder mem_unsigned)
    input  wire [31:0] addr,            // ALU result (byte address)
    input  wire [31:0] wdata,           // rs2 store data

    output wire        mem_misaligned,  // halt cause (§2.2)
    output wire        mem_region_fault,// halt cause (§2.2)
    output wire        mem_accept,      // access accepted into LSQ this cycle
    output wire        load_valid,      // load data available
    output wire [31:0] load_result,     // extended load value -> writeback

    // ---- LSQ-facing (downstream, §4.5) ----
    output wire        enq_valid,       // a legal access wants to enqueue
    input  wire        enq_ready,       // LSQ has room
    output wire        enq_we,          // store/load
    output wire [1:0]  enq_size,        // = mem_size
    output wire [31:0] enq_addr,        // = addr
    output wire [31:0] enq_wdata,       // LSB-aligned store data (size governs byte count)
    input  wire        load_resp_valid, // LSQ returning a load's raw bytes
    input  wire [31:0] load_resp_rdata  // LSB-aligned raw bytes (forward / D$ / bus)
);

    localparam [1:0] SIZE_B = 2'b00, SIZE_H = 2'b01, SIZE_W = 2'b10;
    localparam [1:0] REGION_CODE = 2'b00, REGION_RESERVED = 2'b11;

    // ---- Alignment: natural alignment required (§2.2) ----
    wire misaligned = (mem_size == SIZE_W && addr[1:0] != 2'b00)   // word: 4-byte
                   || (mem_size == SIZE_H && addr[0]   != 1'b0);   // halfword: 2-byte
                                                                    // byte: always aligned

    // ---- Region legality (§5.1 decode on top two address bits) ----
    wire [1:0] region        = addr[31:30];
    wire       reserved      = (region == REGION_RESERVED);        // any access -> halt
    wire       store_ro_code = mem_write && (region == REGION_CODE)
                                          && (MEM_CONFIG == "FLASH_RAM"); // read-only code region

    assign mem_misaligned   = mem_en && misaligned;
    assign mem_region_fault = mem_en && (reserved || store_ro_code);

    // ---- Enqueue: a faulting access never posts (precise halt, §2.2) ----
    assign enq_valid  = mem_en && !mem_misaligned && !mem_region_fault;
    assign mem_accept = enq_valid && enq_ready;

    // ---- Store formatting: zero subword cost — byte-addressable SPI + LSB-aligned
    //      bus means no lane placement and no read-modify-write (§4.1). ----
    assign enq_we    = mem_write;
    assign enq_size  = mem_size;
    assign enq_addr  = addr;
    assign enq_wdata = wdata;

    // ---- Load extension: the only ENABLE_SUBWORD cost. The LSQ returns the
    //      requested subword already LSB-aligned (§5.1), so the LSU only extends
    //      — no lane mux, no addr[1:0] on the load path. ----
    assign load_valid = load_resp_valid;

    generate
        if (ENABLE_SUBWORD) begin : g_extend
            reg [31:0] ext;
            always @(*) begin
                case (mem_size)
                    SIZE_B:  ext = mem_unsigned ? {24'b0, load_resp_rdata[7:0]}
                                                : {{24{load_resp_rdata[7]}},  load_resp_rdata[7:0]};
                    SIZE_H:  ext = mem_unsigned ? {16'b0, load_resp_rdata[15:0]}
                                                : {{16{load_resp_rdata[15]}}, load_resp_rdata[15:0]};
                    default: ext = load_resp_rdata;   // word
                endcase
            end
            assign load_result = ext;
        end else begin : g_word_only
            assign load_result = load_resp_rdata;     // loads are word-only
        end
    endgenerate

endmodule

`default_nettype wire
