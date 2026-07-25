// cpu_core.v — multi-cycle RV32E core: FSM control + the datapath it sequences.
//
// The CPU core proper. It instantiates the four shared datapath blocks
// internally — decoder (comb), alu (comb, {mod,funct3} re-encoded per §4.1),
// register_file (USE_E_EXT=1, posedge), lsu (subword lanes + legality) — and
// exposes only the two decoupled bus interfaces:
//
//   prefetch (instr side) <-> cpu_core <-> lsu -> lsq (data side)
//
// soc_top wires those two FIFO decouplers and the status pins; it holds no core
// datapath. Both control variants live here, picked by the CORE_ARCH generate:
//
//   g_multicycle (§4.2): FETCH->DECODE->EXECUTE->[EXECUTE2]->[MEM]->WRITEBACK
//     "No second adder": PC+imm (branch target) and PC+4 (link) reuse the single
//     ALU in EXECUTE2. One instruction in flight.
//
//   g_pipelined  (§4.3): 4-stage IF -> ID -> EX -> WB (the doc sketches three;
//     regread is split into ID so the two heavy paths, regread and ALU, sit in
//     separate stages). The split reintroduces the distance-1 RAW hazard, so EX
//     adds one EX/WB->EX operand forward; distance-2 rides the rf write-through
//     bypass for free. Taken control transfers cost a 2-cycle bubble.
//
// In both, redirect fires only on taken branch / JAL / JALR; sequential and
// not-taken flow straight from the prefetch FIFO, and any halt cause funnels to
// a HALTED state (exit: reset only) that drains the LSQ before `halted` rises.
//
// See docs/microarchitecture/cpu_core.md (refines docs/architecture.md
// §2.2, §4.1, §4.2, §4.3, §4.4, §4.5, §8).

`default_nettype none

module cpu_core #(
    parameter CORE_ARCH      = "MULTICYCLE",  // only "MULTICYCLE" implemented here
    parameter RV32E          = 1,             // decoder: x16-x31 references halt illegal
    parameter ENABLE_SUBWORD = 1,             // decoder/lsu: byte/half loads & stores
    parameter MEM_CONFIG     = "FLASH_RAM"    // lsu: code region read-only
) (
    input  wire        clk,
    input  wire        rst_n,           // async active-low

    // ---- Instruction side (§4.4 prefetch) ----
    input  wire        instr_valid,
    input  wire [31:0] instr,
    input  wire [31:0] instr_pc,
    output wire        instr_ready,     // pop the FIFO head
    output wire        redirect_valid,  // taken branch / JAL / JALR
    output wire [31:0] redirect_pc,
    output wire        halt,            // stop fetching (drives prefetch.halt & lsq.halt)

    // ---- Data side (§4.5 LSQ, via internal LSU) ----
    output wire        enq_valid,
    input  wire        enq_ready,
    output wire        enq_we,
    output wire [1:0]  enq_size,
    output wire [31:0] enq_addr,
    output wire [31:0] enq_wdata,
    input  wire        load_resp_valid,
    input  wire [31:0] load_resp_rdata,
    input  wire        lsq_empty,       // = lsq.drained (§2.2 halt gate)

    // ---- Status ----
    output wire        halted,          // HALTED and LSQ drained (§2.2 pin)

    // ---- Debug taps (§7): pure observability, no effect on core behavior ----
    output wire        retire,          // 1-cycle pulse per instruction reaching WB
    output wire        fetch_stall      // core waiting on an empty prefetch FIFO
);

    generate
    if (CORE_ARCH == "MULTICYCLE") begin : g_multicycle

    // -------------------------------------------------------------------
    // FSM states
    // -------------------------------------------------------------------
    localparam [2:0]
        S_FETCH  = 3'd0,
        S_DECODE = 3'd1,
        S_EXEC   = 3'd2,
        S_EXEC2  = 3'd3,
        S_MEM    = 3'd4,
        S_WB     = 3'd5,
        S_HALT   = 3'd6;

    // Decoder select encodings (mirror src/core/decoder.v)
    localparam A_PC  = 1'b1;                        // alu_a_sel: 0=RS1, 1=PC
    localparam B_IMM = 1'b1;                        // alu_b_sel: 0=RS2, 1=IMM
    localparam [1:0] RES_ALU = 2'd0, RES_MEM = 2'd1, RES_PC4 = 2'd2, RES_IMM = 2'd3;
    localparam [3:0] ALU_ADD = 4'b0000;            // {mod,funct3} ADD (§4.1)

    // -------------------------------------------------------------------
    // Architectural / pipeline registers
    // -------------------------------------------------------------------
    reg  [2:0]  state;
    reg  [31:0] ir;             // latched instruction (decoder input, stable per-instr)
    reg  [31:0] pc;             // latched PC of the instruction in flight
    reg  [31:0] rs1_val;        // latched regfile read (breaks regread->ALU path)
    reg  [31:0] rs2_val;
    reg  [31:0] alu_res;        // primary ALU result / address / (EXEC2) JAL/JALR link
    reg  [31:0] target;         // redirect destination (JAL/JALR/taken branch)
    reg         branch_taken;   // latched branch decision
    reg  [31:0] load_data;      // latched, LSU-extended load value

    // -------------------------------------------------------------------
    // Decoder (combinational off the stable `ir`)
    // -------------------------------------------------------------------
    wire [4:0]  rs1_addr, rs2_addr, rd_addr;
    wire [31:0] imm;
    wire [3:0]  alu_op;
    wire        alu_a_sel, alu_b_sel;
    wire [1:0]  result_sel;
    wire        rd_wen;
    wire        mem_read, mem_write, mem_unsigned;
    wire [1:0]  mem_size;
    wire        is_branch, is_jal, is_jalr, is_ecall, is_ebreak, illegal;
    wire [2:0]  branch_cond;

    decoder #(
        .RV32E          (RV32E),
        .ENABLE_SUBWORD (ENABLE_SUBWORD)
    ) u_decoder (
        .instr        (ir),
        .rs1_addr     (rs1_addr),
        .rs2_addr     (rs2_addr),
        .rd_addr      (rd_addr),
        .imm          (imm),
        .alu_op       (alu_op),
        .alu_a_sel    (alu_a_sel),
        .alu_b_sel    (alu_b_sel),
        .result_sel   (result_sel),
        .rd_wen       (rd_wen),
        .mem_read     (mem_read),
        .mem_write    (mem_write),
        .mem_size     (mem_size),
        .mem_unsigned (mem_unsigned),
        .is_branch    (is_branch),
        .branch_cond  (branch_cond),
        .is_jal       (is_jal),
        .is_jalr      (is_jalr),
        .is_ecall     (is_ecall),
        .is_ebreak    (is_ebreak),
        .illegal      (illegal)
    );

    // -------------------------------------------------------------------
    // Register file (USE_E_EXT=1, posedge write). Reads are combinational off
    // the decoder's raw fields; write occurs in WRITEBACK.
    // -------------------------------------------------------------------
    wire [31:0] rs1_data, rs2_data;
    wire        wb_we = (state == S_WB) && rd_wen;
    reg  [31:0] rd_data;

    always @(*) begin
        case (result_sel)
            RES_MEM:  rd_data = load_data;          // load
            RES_IMM:  rd_data = imm;                // LUI
            default:  rd_data = alu_res;            // RES_ALU / RES_PC4 (link kept in alu_res)
        endcase
    end

    register_file #(
        .WRITE_EDGE ("posedge"),
        .USE_E_EXT  (1)
    ) u_rf (
        .clk      (clk),
        .rst_n    (rst_n),
        .rs1_addr (rs1_addr),
        .rs2_addr (rs2_addr),
        .rd_addr  (rd_addr),
        .rd_data  (rd_data),
        .rd_wen   (wb_we),
        .rs1_data (rs1_data),
        .rs2_data (rs2_data)
    );

    // -------------------------------------------------------------------
    // ALU with a state-driven operand mux (§4.2, no second adder):
    //   EXECUTE : decoder-selected operands and op (primary pass).
    //   EXECUTE2: a=PC, b=imm (branch target) or 4 (link), op=ADD (secondary).
    // -------------------------------------------------------------------
    wire        in_exec2 = (state == S_EXEC2);
    wire [31:0] alu_a = in_exec2 ? pc
                                 : (alu_a_sel == A_PC  ? pc  : rs1_val);
    wire [31:0] alu_b = in_exec2 ? (is_branch ? imm : 32'd4)
                                 : (alu_b_sel == B_IMM ? imm : rs2_val);
    wire [3:0]  alu_op_eff = in_exec2 ? ALU_ADD : alu_op;

    wire [31:0] alu_out;
    wire        alu_zero;

    alu u_alu (
        .alu_op          (alu_op_eff),
        .alu_input_a     (alu_a),
        .alu_input_b     (alu_b),
        .alu_output      (alu_out),
        .alu_output_zero (alu_zero)
    );

    // Branch decision off the primary-pass flags (SUB->zero, SLT/SLTU->bit0).
    wire branch_taken_now = branch_cond[2] ? (branch_cond[0] ^ alu_out[0])
                                           : (branch_cond[0] ^ alu_zero);

    // Jump target (JALR clears bit 0, §2.2). A control-transfer target faults
    // when bit 1 is set (misaligned) or bit 31 is set (peripheral/reserved, §4.4).
    wire [31:0] jump_target = is_jalr ? (alu_out & ~32'h1) : alu_out;
    wire        target_fault_jump   = jump_target[1] || jump_target[31];
    wire        target_fault_branch = alu_out[1]    || alu_out[31];

    // -------------------------------------------------------------------
    // LSU (combinational). mem_en asserted only in MEM; a load holds MEM (and
    // mem_en) until load_valid, a store until mem_accept. LSU gates enq on
    // legality so a faulting access never posts (§4.1).
    // -------------------------------------------------------------------
    wire        lsu_mem_en = (state == S_MEM);
    wire        mem_misaligned, mem_region_fault, mem_accept, load_valid;
    wire [31:0] load_result;

    lsu #(
        .ENABLE_SUBWORD (ENABLE_SUBWORD),
        .MEM_CONFIG     (MEM_CONFIG)
    ) u_lsu (
        .mem_en           (lsu_mem_en),
        .mem_write        (mem_write),
        .mem_size         (mem_size),
        .mem_unsigned     (mem_unsigned),
        .addr             (alu_res),
        .wdata            (rs2_val),
        .mem_misaligned   (mem_misaligned),
        .mem_region_fault (mem_region_fault),
        .mem_accept       (mem_accept),
        .load_valid       (load_valid),
        .load_result      (load_result),
        .enq_valid        (enq_valid),
        .enq_ready        (enq_ready),
        .enq_we           (enq_we),
        .enq_size         (enq_size),
        .enq_addr         (enq_addr),
        .enq_wdata        (enq_wdata),
        .load_resp_valid  (load_resp_valid),
        .load_resp_rdata  (load_resp_rdata)
    );

    wire is_mem      = mem_read || mem_write;
    wire mem_fault   = mem_misaligned || mem_region_fault;
    wire decode_halt = illegal || is_ecall || is_ebreak;

    // -------------------------------------------------------------------
    // FSM + datapath registers
    // -------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state        <= S_FETCH;
            ir           <= 32'b0;
            pc           <= 32'b0;
            rs1_val      <= 32'b0;
            rs2_val      <= 32'b0;
            alu_res      <= 32'b0;
            target       <= 32'b0;
            branch_taken <= 1'b0;
            load_data    <= 32'b0;
        end else begin
            case (state)
                // -----------------------------------------------------------
                S_FETCH: begin
                    if (instr_valid) begin
                        ir    <= instr;         // stable for the rest of the instruction
                        pc    <= instr_pc;
                        state <= S_DECODE;
                    end
                end

                // -----------------------------------------------------------
                S_DECODE: begin
                    rs1_val <= rs1_data;        // break regread->ALU path
                    rs2_val <= rs2_data;
                    if (decode_halt)
                        state <= S_HALT;
                    else
                        state <= S_EXEC;
                end

                // -----------------------------------------------------------
                S_EXEC: begin                   // primary ALU pass
                    alu_res <= alu_out;         // result / address (link overwritten in EXEC2)
                    if (is_mem) begin
                        state <= S_MEM;
                    end else if (is_branch) begin
                        branch_taken <= branch_taken_now;
                        state <= branch_taken_now ? S_EXEC2 : S_WB;
                    end else if (is_jal || is_jalr) begin
                        target <= jump_target;
                        state  <= target_fault_jump ? S_HALT : S_EXEC2;
                    end else begin              // ALU / LUI / AUIPC / FENCE
                        state <= S_WB;
                    end
                end

                // -----------------------------------------------------------
                S_EXEC2: begin                  // the one secondary ALU pass
                    if (is_branch) begin        // taken branch: target = PC + imm
                        target <= alu_out;
                        state  <= target_fault_branch ? S_HALT : S_WB;
                    end else begin              // JAL/JALR: link = PC + 4
                        alu_res <= alu_out;
                        state   <= S_WB;
                    end
                end

                // -----------------------------------------------------------
                S_MEM: begin
                    if (mem_fault) begin        // never posts (LSU gated enq)
                        state <= S_HALT;
                    end else if (mem_write) begin
                        if (mem_accept)         // store posted
                            state <= S_WB;
                    end else begin
                        if (load_valid) begin   // load data returned
                            load_data <= load_result;
                            state     <= S_WB;
                        end
                    end
                end

                // -----------------------------------------------------------
                S_WB: begin                     // rf write via wb_we; redirect below
                    state <= S_FETCH;
                end

                // -----------------------------------------------------------
                S_HALT: begin
                    state <= S_HALT;            // exit only via reset
                end

                default: state <= S_FETCH;
            endcase
        end
    end

    // -------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------
    assign instr_ready    = (state == S_FETCH) && instr_valid;
    assign redirect_valid = (state == S_WB) &&
                            (is_jal || is_jalr || (is_branch && branch_taken));
    assign redirect_pc    = target;
    assign halt           = (state == S_HALT);
    assign halted         = (state == S_HALT) && lsq_empty;

    // Debug taps (§7): retire pulses once per completed instruction (WB is a
    // single unconditional cycle -> S_FETCH); fetch_stall marks a starved fetch.
    assign retire         = (state == S_WB);
    assign fetch_stall    = (state == S_FETCH) && !instr_valid;

    end else begin : g_pipelined

    // ===================================================================
    // CORE_ARCH == "PIPELINED" (§4.3): 4-stage IF / ID / EX / WB.
    //   IF : pop the prefetch FIFO head             -> IF/ID
    //   ID : decode + regfile read                  -> ID/EX
    //   EX : ALU + branch/target + mem-issue (LSU)  -> EX/WB
    //   WB : regfile write (drives the rf write port from EX/WB)
    // See docs/microarchitecture/cpu_core.md "PIPELINED variant".
    // ===================================================================

    // Decoder select encodings (mirror src/core/decoder.v)
    localparam A_PC  = 1'b1;                        // alu_a_sel: 0=RS1, 1=PC
    localparam B_IMM = 1'b1;                        // alu_b_sel: 0=RS2, 1=IMM
    localparam [1:0] RES_ALU = 2'd0, RES_MEM = 2'd1, RES_PC4 = 2'd2, RES_IMM = 2'd3;

    // -------------------------------------------------------------------
    // Pipeline registers
    // -------------------------------------------------------------------
    // IF/ID: the raw fetched word + its PC.
    reg         valid_id;
    reg  [31:0] ir_id;
    reg  [31:0] pc_id;

    // ID/EX: decode is spent in ID; EX only consumes this bundle.
    reg         valid_ex;
    reg  [31:0] pc_ex;
    reg  [31:0] rs1_val, rs2_val;       // regfile reads captured in ID (pre-forward)
    reg  [4:0]  rs1_addr_ex, rs2_addr_ex; // source regs -> distance-1 forward compare
    reg  [31:0] imm_ex;
    reg  [3:0]  alu_op_ex;
    reg         alu_a_sel_ex, alu_b_sel_ex;
    reg  [1:0]  result_sel_ex;
    reg  [4:0]  rd_addr_ex;
    reg         rd_wen_ex;
    reg         mem_read_ex, mem_write_ex, mem_unsigned_ex;
    reg  [1:0]  mem_size_ex;
    reg         is_branch_ex, is_jal_ex, is_jalr_ex;
    reg  [2:0]  branch_cond_ex;
    reg         decode_halt_ex;         // illegal | ECALL | EBREAK (carried from ID)

    // EX/WB: drives the rf write port in WB.
    reg         valid_wb;
    reg  [4:0]  wb_rd_addr;
    reg         wb_rd_wen;              // x0-guarded (never set for rd==x0)
    reg  [31:0] wb_data;

    // Sticky halt (exit: reset only).
    reg         halted_state;

    // -------------------------------------------------------------------
    // ID stage: decoder (combinational off ir_id)
    // -------------------------------------------------------------------
    wire [4:0]  rs1_addr, rs2_addr, rd_addr;
    wire [31:0] imm;
    wire [3:0]  alu_op;
    wire        alu_a_sel, alu_b_sel;
    wire [1:0]  result_sel;
    wire        rd_wen;
    wire        mem_read, mem_write, mem_unsigned;
    wire [1:0]  mem_size;
    wire        is_branch, is_jal, is_jalr, is_ecall, is_ebreak, illegal;
    wire [2:0]  branch_cond;

    decoder #(
        .RV32E          (RV32E),
        .ENABLE_SUBWORD (ENABLE_SUBWORD)
    ) u_decoder (
        .instr        (ir_id),
        .rs1_addr     (rs1_addr),
        .rs2_addr     (rs2_addr),
        .rd_addr      (rd_addr),
        .imm          (imm),
        .alu_op       (alu_op),
        .alu_a_sel    (alu_a_sel),
        .alu_b_sel    (alu_b_sel),
        .result_sel   (result_sel),
        .rd_wen       (rd_wen),
        .mem_read     (mem_read),
        .mem_write    (mem_write),
        .mem_size     (mem_size),
        .mem_unsigned (mem_unsigned),
        .is_branch    (is_branch),
        .branch_cond  (branch_cond),
        .is_jal       (is_jal),
        .is_jalr      (is_jalr),
        .is_ecall     (is_ecall),
        .is_ebreak    (is_ebreak),
        .illegal      (illegal)
    );

    wire decode_halt = illegal || is_ecall || is_ebreak;

    // -------------------------------------------------------------------
    // Register file (USE_E_EXT=1, posedge write-through). Reads happen in ID
    // (combinational off the decoder fields); the write port is driven by the
    // EX/WB register in WB. ID-read and WB-write coincide each cycle, so the
    // rf bypass (rf.v:57) supplies distance-2 forwarding for free.
    // -------------------------------------------------------------------
    wire [31:0] rs1_data, rs2_data;
    wire        wb_we = valid_wb && wb_rd_wen;

    register_file #(
        .WRITE_EDGE ("posedge"),
        .USE_E_EXT  (1)
    ) u_rf (
        .clk      (clk),
        .rst_n    (rst_n),
        .rs1_addr (rs1_addr),
        .rs2_addr (rs2_addr),
        .rd_addr  (wb_rd_addr),
        .rd_data  (wb_data),
        .rd_wen   (wb_we),
        .rs1_data (rs1_data),
        .rs2_data (rs2_data)
    );

    // -------------------------------------------------------------------
    // EX stage: distance-1 forward, then ALU + branch/target + mem-issue.
    // -------------------------------------------------------------------
    // Single forward source (EX/WB is always the youngest producer), so a plain
    // mux — no priority encoder. wb_rd_wen already implies valid + non-x0.
    wire fwd_a = wb_rd_wen && (rs1_addr_ex == wb_rd_addr);
    wire fwd_b = wb_rd_wen && (rs2_addr_ex == wb_rd_addr);
    wire [31:0] ex_rs1 = fwd_a ? wb_data : rs1_val;
    wire [31:0] ex_rs2 = fwd_b ? wb_data : rs2_val;

    wire [31:0] alu_a = (alu_a_sel_ex == A_PC)  ? pc_ex  : ex_rs1;
    wire [31:0] alu_b = (alu_b_sel_ex == B_IMM) ? imm_ex : ex_rs2;

    wire [31:0] alu_out;
    wire        alu_zero;

    alu u_alu (
        .alu_op          (alu_op_ex),
        .alu_input_a     (alu_a),
        .alu_input_b     (alu_b),
        .alu_output      (alu_out),
        .alu_output_zero (alu_zero)
    );

    // Branch decision off the ALU compare (SUB->zero, SLT/SLTU->bit0).
    wire branch_taken_now = branch_cond_ex[2] ? (branch_cond_ex[0] ^ alu_out[0])
                                              : (branch_cond_ex[0] ^ alu_zero);

    // Control-transfer target/link. Dedicated adders (single-cycle EX, no
    // EXECUTE2): branch uses pc+imm because the ALU is busy comparing; JAL/JALR
    // reuse the ALU for their target (pc+imm / rs1+imm) and just need pc+4.
    wire [31:0] branch_target = pc_ex + imm_ex;
    wire [31:0] link_value    = pc_ex + 32'd4;
    wire [31:0] ctrl_target   = is_branch_ex ? branch_target
                              : is_jalr_ex   ? (alu_out & ~32'h1)  // rs1+imm, bit0 cleared
                                             : alu_out;             // JAL: pc+imm
    wire ctrl_taken        = (is_branch_ex && branch_taken_now) || is_jal_ex || is_jalr_ex;
    // A taken target faults on bit1 (misaligned) or bit31 (peripheral/reserved).
    wire ctrl_target_fault = ctrl_taken && (ctrl_target[1] || ctrl_target[31]);

    // Writeback value by result_sel (RES_PC4 -> pc+4 directly; no EXECUTE2).
    reg [31:0] wb_data_ex;

    // -------------------------------------------------------------------
    // LSU (combinational). mem_en asserted while a legal mem instruction sits
    // in EX; a load holds EX until load_valid, a store until mem_accept. Gated
    // by !decode_halt (an illegal subword op never issues) and !halted_state.
    // -------------------------------------------------------------------
    wire is_mem_ex   = mem_read_ex || mem_write_ex;
    wire lsu_mem_en  = valid_ex && is_mem_ex && !decode_halt_ex && !halted_state;
    wire mem_misaligned, mem_region_fault, mem_accept, load_valid;
    wire [31:0] load_result;

    lsu #(
        .ENABLE_SUBWORD (ENABLE_SUBWORD),
        .MEM_CONFIG     (MEM_CONFIG)
    ) u_lsu (
        .mem_en           (lsu_mem_en),
        .mem_write        (mem_write_ex),
        .mem_size         (mem_size_ex),
        .mem_unsigned     (mem_unsigned_ex),
        .addr             (alu_out),        // rs1+imm (ALU computes the address)
        .wdata            (ex_rs2),         // forwarded store data
        .mem_misaligned   (mem_misaligned),
        .mem_region_fault (mem_region_fault),
        .mem_accept       (mem_accept),
        .load_valid       (load_valid),
        .load_result      (load_result),
        .enq_valid        (enq_valid),
        .enq_ready        (enq_ready),
        .enq_we           (enq_we),
        .enq_size         (enq_size),
        .enq_addr         (enq_addr),
        .enq_wdata        (enq_wdata),
        .load_resp_valid  (load_resp_valid),
        .load_resp_rdata  (load_resp_rdata)
    );

    always @(*) begin
        case (result_sel_ex)
            RES_MEM:  wb_data_ex = load_result;   // load (LSU-extended)
            RES_IMM:  wb_data_ex = imm_ex;        // LUI
            RES_PC4:  wb_data_ex = link_value;    // JAL/JALR link
            default:  wb_data_ex = alu_out;       // RES_ALU (incl. AUIPC)
        endcase
    end

    // -------------------------------------------------------------------
    // Control: stall / flush / halt (all resolved in EX)
    // -------------------------------------------------------------------
    wire mem_fault  = mem_misaligned || mem_region_fault;
    wire mem_wait   = is_mem_ex && ((mem_write_ex && !mem_accept) ||
                                    (mem_read_ex  && !load_valid));
    wire ex_halt_cause = valid_ex && (decode_halt_ex ||
                                      (is_mem_ex && mem_fault) ||
                                      ctrl_target_fault);
    wire ex_stall      = valid_ex && !ex_halt_cause && mem_wait;
    wire shift         = !ex_stall && !halted_state;            // ID->EX, IF->ID, pop
    wire ex_produce_wb = valid_ex && !ex_stall && !ex_halt_cause;
    wire flush         = shift && valid_ex && ctrl_taken && !ex_halt_cause;
    // Younger slots (ID, IF) are squashed on a taken transfer or on halt entry.
    wire squash_front  = flush || ex_halt_cause;

    // -------------------------------------------------------------------
    // Sequential: advance the three pipeline registers + halt latch
    // -------------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_id     <= 1'b0;  ir_id <= 32'b0;  pc_id <= 32'b0;
            valid_ex     <= 1'b0;  pc_ex <= 32'b0;
            rs1_val      <= 32'b0; rs2_val <= 32'b0;
            rs1_addr_ex  <= 5'b0;  rs2_addr_ex <= 5'b0;
            imm_ex       <= 32'b0; alu_op_ex <= 4'b0;
            alu_a_sel_ex <= 1'b0;  alu_b_sel_ex <= 1'b0;
            result_sel_ex<= 2'b0;  rd_addr_ex <= 5'b0;  rd_wen_ex <= 1'b0;
            mem_read_ex  <= 1'b0;  mem_write_ex <= 1'b0;
            mem_size_ex  <= 2'b0;  mem_unsigned_ex <= 1'b0;
            is_branch_ex <= 1'b0;  is_jal_ex <= 1'b0;  is_jalr_ex <= 1'b0;
            branch_cond_ex <= 3'b0; decode_halt_ex <= 1'b0;
            valid_wb     <= 1'b0;  wb_rd_addr <= 5'b0;  wb_rd_wen <= 1'b0;  wb_data <= 32'b0;
            halted_state <= 1'b0;
        end else begin
            // ---- EX -> EX/WB (retire, or bubble) ----
            if (ex_produce_wb) begin
                valid_wb   <= 1'b1;
                wb_rd_addr <= rd_addr_ex;
                wb_rd_wen  <= rd_wen_ex && (rd_addr_ex != 5'b0);  // x0 guard
                wb_data    <= wb_data_ex;
            end else begin
                valid_wb   <= 1'b0;
                wb_rd_wen  <= 1'b0;                                // no write on a bubble
            end

            // ---- Halt latch (set-only; older WB instr still retires above) ----
            if (ex_halt_cause)
                halted_state <= 1'b1;

            // ---- IF/ID and ID/EX advance (frozen while ex_stall or halted) ----
            if (shift) begin
                // ID -> EX
                if (squash_front) begin
                    valid_ex <= 1'b0;              // squash the younger ID instruction
                end else begin
                    valid_ex        <= valid_id;
                    pc_ex           <= pc_id;
                    rs1_val         <= rs1_data;   // rf read (bypassed) captured here
                    rs2_val         <= rs2_data;
                    rs1_addr_ex     <= rs1_addr;
                    rs2_addr_ex     <= rs2_addr;
                    imm_ex          <= imm;
                    alu_op_ex       <= alu_op;
                    alu_a_sel_ex    <= alu_a_sel;
                    alu_b_sel_ex    <= alu_b_sel;
                    result_sel_ex   <= result_sel;
                    rd_addr_ex      <= rd_addr;
                    rd_wen_ex       <= rd_wen;
                    mem_read_ex     <= mem_read;
                    mem_write_ex    <= mem_write;
                    mem_size_ex     <= mem_size;
                    mem_unsigned_ex <= mem_unsigned;
                    is_branch_ex    <= is_branch;
                    branch_cond_ex  <= branch_cond;
                    is_jal_ex       <= is_jal;
                    is_jalr_ex      <= is_jalr;
                    decode_halt_ex  <= decode_halt;
                end

                // IF -> ID
                if (squash_front) begin
                    valid_id <= 1'b0;              // squash the younger IF instruction
                end else if (instr_valid) begin
                    valid_id <= 1'b1;
                    ir_id    <= instr;             // pop the FIFO head
                    pc_id    <= instr_pc;
                end else begin
                    valid_id <= 1'b0;              // fetch starved -> bubble
                end
            end else if (ex_stall) begin
                // Forward capture: while a mem instruction stalls in EX, latch its
                // resolved operands so a distance-1 forward survives the whole
                // stall (the forward is live only the cycle its producer is in
                // WB). First stall cycle captures the still-live forwarded value;
                // later cycles are idempotent (ex_rs* == rs*_val once fwd drops).
                rs1_val <= ex_rs1;
                rs2_val <= ex_rs2;
            end
        end
    end

    // -------------------------------------------------------------------
    // Outputs
    // -------------------------------------------------------------------
    assign instr_ready    = shift && !squash_front && instr_valid;  // pop this cycle
    assign redirect_valid = flush;
    assign redirect_pc    = ctrl_target;
    assign halt           = halted_state;
    assign halted         = halted_state && lsq_empty;

    // Debug taps (§7): retire pulses once per instruction reaching WB;
    // fetch_stall marks a cycle the front end wants a word but the FIFO is empty.
    assign retire         = valid_wb;
    assign fetch_stall    = shift && !squash_front && !instr_valid;

    end
    endgenerate

endmodule

`default_nettype wire
