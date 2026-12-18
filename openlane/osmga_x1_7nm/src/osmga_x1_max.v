`default_nettype none

module osmga_x1_max #(
    parameter LANES = 12 // 12 x FP32 Shader Lanes = 60 GFLOPS @ 2.5 GHz
)(
    input  wire                   clk,
    input  wire                   rst_n,
    // Instruction Fetch Interface
    input  wire                   inst_valid,
    input  wire [31:0]            inst_word,   // [31:28]=opcode, [26:23]=rd, [21:18]=rs1, [16:13]=rs2, [11:8]=rs3
    // 384-bit External Texture / Vector Load Port
    input  wire                   load_en,
    input  wire [3:0]             load_addr,
    input  wire [(LANES*32)-1:0]  load_data,
    // 384-bit Core Result Output Bus
    output wire                   core_valid_out,
    output wire [(LANES*32)-1:0]  core_res_out
);

    // Complete 12-Opcode AAA 3D Shader ISA
    localparam OP_NOP      = 4'h0;
    localparam OP_FMA      = 4'h1; // rd = (rs1 * rs2) + rs3
    localparam OP_FMUL     = 4'h2; // rd = (rs1 * rs2) + 0.0
    localparam OP_FADD     = 4'h3; // rd = (rs1 * 1.0) + rs3
    localparam OP_FSUB     = 4'h4; // rd = (rs1 * 1.0) - rs3
    localparam OP_FMIN     = 4'h5; // rd = min(rs1, rs2)
    localparam OP_FMAX     = 4'h6; // rd = max(rs1, rs2)
    localparam OP_FSEL     = 4'h7; // rd = (rs1 < 0.0) ? rs2 : rs3  (Z-Buffer / Alpha Select)
    localparam OP_FRSQR    = 4'h8; // rd = 1.0 / sqrt(rs1)          (3D Normal Normalization)
    localparam OP_FRCP     = 4'h9; // rd = 1.0 / rs1                (3D Perspective Divide)
    localparam OP_FABS_NEG = 4'hA; // rd = rs2[0] ? -rs1 : abs(rs1)
    localparam OP_VAND     = 4'hB; // rd = rs1 & rs2                (UV Masking)

    wire [3:0] opcode   = inst_word[31:28];
    wire [3:0] rd_addr  = inst_word[26:23];
    wire [3:0] rs1_addr = inst_word[21:18];
    wire [3:0] rs2_addr = inst_word[16:13];
    wire [3:0] rs3_addr = inst_word[11:8];

    // 16 x 384-bit Vector Register File (12 FP32 lanes wide per register)
    reg [(LANES*32)-1:0] vreg [0:15];

    wire [(LANES*32)-1:0] rs1_val = (rs1_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs1_addr];
    wire [(LANES*32)-1:0] rs2_val = (rs2_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs2_addr];
    wire [(LANES*32)-1:0] rs3_val = (rs3_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs3_addr];

    localparam [(LANES*32)-1:0] VEC_ZERO = {(LANES*32){1'b0}};
    localparam [(LANES*32)-1:0] VEC_ONE  = {LANES{32'h3F800000}};

    wire is_fma_op = (opcode == OP_FMA) || (opcode == OP_FMUL) || (opcode == OP_FADD) || (opcode == OP_FSUB);
    wire is_sfu_op = inst_valid && (opcode != OP_NOP) && !is_fma_op;

    reg                  fma_valid_in;
    reg [(LANES*32)-1:0] op_a_vec, op_b_vec, op_c_vec;

    // 4-cycle destination register & Special Function Unit (SFU) pipeline matching FMA latency
    reg [3:0]            rd_pipe  [0:3];
    reg [3:0]            sfu_v_pipe;
    reg [(LANES*32)-1:0] sfu_pipe [0:3];

    // IEEE-754 FP32 Less-Than Comparator helper
    function fp32_lt(input [31:0] a, input [31:0] b);
        begin
            if (a[31] != b[31])
                fp32_lt = a[31]; // Negative < Positive
            else if (a[31] == 1'b0)
                fp32_lt = (a[30:0] < b[30:0]);
            else
                fp32_lt = (a[30:0] > b[30:0]);
        end
    endfunction

    // Compute Special Function Unit (SFU) operations across all 12 lanes
    reg [(LANES*32)-1:0] sfu_comb_vec;
    integer k;
    reg [31:0] la, lb, lc;
    always @(*) begin
        for (k = 0; k < LANES; k = k + 1) begin
            la = rs1_val[k*32 +: 32];
            lb = rs2_val[k*32 +: 32];
            lc = rs3_val[k*32 +: 32];
            case (opcode)
                OP_FMIN:     sfu_comb_vec[k*32 +: 32] = fp32_lt(la, lb) ? la : lb;
                OP_FMAX:     sfu_comb_vec[k*32 +: 32] = fp32_lt(la, lb) ? lb : la;
                OP_FSEL:     sfu_comb_vec[k*32 +: 32] = la[31] ? lb : lc;
                OP_FRSQR:    sfu_comb_vec[k*32 +: 32] = 32'h5F3759DF - (la >> 1); // Fast IEEE-754 InvSqrt!
                OP_FRCP:     sfu_comb_vec[k*32 +: 32] = 32'h7EF311C3 - la;        // Fast IEEE-754 Reciprocal!
                OP_FABS_NEG: sfu_comb_vec[k*32 +: 32] = {lb[0] ? ~la[31] : 1'b0, la[30:0]};
                OP_VAND:     sfu_comb_vec[k*32 +: 32] = la & lb;
                default:     sfu_comb_vec[k*32 +: 32] = 32'd0;
            endcase
        end
    end

    // Flip sign bits of every lane in rs3 for OP_FSUB (D = A*1.0 - C)
    reg [(LANES*32)-1:0] rs3_neg_vec;
    integer m;
    always @(*) begin
        for (m = 0; m < LANES; m = m + 1)
            rs3_neg_vec[m*32 +: 32] = {~rs3_val[m*32 + 31], rs3_val[m*32 +: 31]};
    end

    // Pipeline Control & Dispatch
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fma_valid_in <= 1'b0;
            op_a_vec     <= VEC_ZERO;
            op_b_vec     <= VEC_ZERO;
            op_c_vec     <= VEC_ZERO;
            sfu_v_pipe   <= 4'd0;
            rd_pipe[0] <= 4'd0; rd_pipe[1] <= 4'd0; rd_pipe[2] <= 4'd0; rd_pipe[3] <= 4'd0;
            sfu_pipe[0] <= VEC_ZERO; sfu_pipe[1] <= VEC_ZERO;
            sfu_pipe[2] <= VEC_ZERO; sfu_pipe[3] <= VEC_ZERO;
        end else begin
            // Destination register pipeline
            rd_pipe[0] <= rd_addr;
            rd_pipe[1] <= rd_pipe[0];
            rd_pipe[2] <= rd_pipe[1];
            rd_pipe[3] <= rd_pipe[2];

            // FMA Pipe Dispatch (FMA, FMUL, FADD, FSUB)
            if (inst_valid && is_fma_op) begin
                fma_valid_in <= 1'b1;
                op_a_vec     <= rs1_val;
                op_b_vec     <= (opcode == OP_FADD || opcode == OP_FSUB) ? VEC_ONE  : rs2_val;
                op_c_vec     <= (opcode == OP_FMUL) ? VEC_ZERO :
                                (opcode == OP_FSUB) ? rs3_neg_vec : rs3_val;
            end else begin
                fma_valid_in <= 1'b0;
            end

            // SFU Pipe Advance (Matches 4-cycle FMA latency so results retire in order)
            sfu_v_pipe  <= {sfu_v_pipe[2:0], is_sfu_op};
            sfu_pipe[0] <= sfu_comb_vec;
            sfu_pipe[1] <= sfu_pipe[0];
            sfu_pipe[2] <= sfu_pipe[1];
            sfu_pipe[3] <= sfu_pipe[2];
        end
    end

    // Instantiate 12 Parallel FP32 FMA Lanes (24 FLOPs/cycle)
    wire [LANES-1:0]      lane_valid;
    wire [(LANES*32)-1:0] fma_res_vec;

    genvar i;
    generate
        for (i = 0; i < LANES; i = i + 1) begin : gen_osmga_max_lanes
            osmga_fma_lane u_fma_lane (
                .clk       (clk),
                .rst_n     (rst_n),
                .valid_in  (fma_valid_in),
                .op_a      (op_a_vec[i*32 +: 32]),
                .op_b      (op_b_vec[i*32 +: 32]),
                .op_c      (op_c_vec[i*32 +: 32]),
                .valid_out (lane_valid[i]),
                .res_d     (fma_res_vec[i*32 +: 32])
            );
        end
    endgenerate

    // Unified Output Mux (Selects FMA result or SFU result)
    assign core_valid_out = lane_valid[0] | sfu_v_pipe[3];
    assign core_res_out   = lane_valid[0] ? fma_res_vec : sfu_pipe[3];

    // 384-bit Vector Register File Writeback (0..15)
    integer r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (r = 0; r < 16; r = r + 1)
                vreg[r] <= VEC_ZERO;
        end else begin
            if (load_en && load_addr != 4'd0)
                vreg[load_addr] <= load_data;
            else if (core_valid_out && rd_pipe[3] != 4'd0)
                vreg[rd_pipe[3]] <= core_res_out;
        end
    end

    wire _unused = &{inst_word[27], inst_word[22], inst_word[17], inst_word[12], inst_word[7:0], 1'b0};

endmodule
