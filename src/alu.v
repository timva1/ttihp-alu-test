module alu (
    input wire [3:0] alu_op,
    input wire [31:0] alu_input_a,
    input wire [31:0] alu_input_b,
    output reg [31:0] alu_output,
    output reg alu_output_zero
);
    
    // naive implementation (no explicit resource sharing). To test how well logic is optimized.
    // Encoding is {mod, funct3} per docs/architecture.md §4.1 — decoded straight from the
    // instruction (mod = funct7[5] for SUB/SRA, else 0). Drives directly from decoder.alu_op.
    always @(*) begin
        alu_output = 32'hx;
        case (alu_op)
            4'b0000: alu_output = alu_input_a + alu_input_b;                  // ADD
            4'b1000: alu_output = alu_input_a - alu_input_b;                  // SUB
            4'b0001: alu_output = alu_input_a << alu_input_b[4:0];            // SLL
            4'b0010: begin                                                    // SLT (signed)
                alu_output[31:1] = 31'b0;
                alu_output[0] = $signed(alu_input_a) < $signed(alu_input_b);
            end
            4'b0011: begin                                                    // SLTU (unsigned)
                alu_output[31:1] = 31'b0;
                alu_output[0] = alu_input_a < alu_input_b;
            end
            4'b0100: alu_output = alu_input_a ^ alu_input_b;                  // XOR
            4'b0101: alu_output = alu_input_a >> alu_input_b[4:0];            // SRL
            4'b1101: alu_output = $signed(alu_input_a) >>> alu_input_b[4:0];  // SRA
            4'b0110: alu_output = alu_input_a | alu_input_b;                  // OR
            4'b0111: alu_output = alu_input_a & alu_input_b;                  // AND
            default: alu_output = 32'hx;
        endcase
    end

    assign alu_output_zero = ~|alu_output;

endmodule