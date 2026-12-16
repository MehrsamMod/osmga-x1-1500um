`default_nettype none

module osmga_x1_max #(
    parameter LANES = 16 // 16 x FP32 FMA lanes = 32 FLOPs/cycle (80 GFLOPS @ 2.5 GHz)
)(
    input  wire                   clk,
    input  wire                   rst_n,
    // Instruction Fetch Interface
    input  wire                   inst_valid,
    input  wire [31:0]            inst_word,   // [31:28]=opcode, [26:23]=rd, [21:18]=rs1, [16:13]=rs2, [11:8]=rs3
    // 512-bit External Texture / Vector Load Port
    input  wire                   load_en,
    input  wire [3:0]             load_addr,
    input  wire [(LANES*32)-1:0]  load_data,
    // 512-bit Core Result Output Bus
    output wire                   core_valid_out,
    output wire [(LANES*32)-1:0]  core_res_out
);

    localparam OP_NOP  = 4'h0;
    localparam OP_FMA  = 4'h1; // rd = (rs1 * rs2) + rs3
    localparam OP_FMUL = 4'h2; // rd = (rs1 * rs2) + 0.0
    localparam OP_FADD = 4'h3; // rd = (rs1 * 1.0) + rs3

    wire [3:0] opcode   = inst_word[31:28];
    wire [3:0] rd_addr  = inst_word[26:23];
    wire [3:0] rs1_addr = inst_word[21:18];
    wire [3:0] rs2_addr = inst_word[16:13];
    wire [3:0] rs3_addr = inst_word[11:8];

    // 16 x 512-bit Vector Register File (16 FP32 lanes wide per register)
    reg [(LANES*32)-1:0] vreg [0:15];

    wire [(LANES*32)-1:0] rs1_val = (rs1_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs1_addr];
    wire [(LANES*32)-1:0] rs2_val = (rs2_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs2_addr];
    wire [(LANES*32)-1:0] rs3_val = (rs3_addr == 4'd0) ? {(LANES*32){1'b0}} : vreg[rs3_addr];

    localparam [(LANES*32)-1:0] VEC_ZERO = {(LANES*32){1'b0}};
    localparam [(LANES*32)-1:0] VEC_ONE  = {LANES{32'h3F800000}};

    reg                  fma_valid_in;
    reg [(LANES*32)-1:0] op_a_vec, op_b_vec, op_c_vec;

    // 4-cycle destination register pipeline matching FMA latency
    reg [3:0] rd_pipe [0:3];
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            rd_pipe[0] <= 4'd0; rd_pipe[1] <= 4'd0;
            rd_pipe[2] <= 4'd0; rd_pipe[3] <= 4'd0;
        end else begin
            rd_pipe[0] <= rd_addr;
            rd_pipe[1] <= rd_pipe[0];
            rd_pipe[2] <= rd_pipe[1];
            rd_pipe[3] <= rd_pipe[2];
        end
    end

    // SIMT Instruction Decode & Operand Dispatch
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            fma_valid_in <= 1'b0;
            op_a_vec     <= VEC_ZERO;
            op_b_vec     <= VEC_ZERO;
            op_c_vec     <= VEC_ZERO;
        end else if (inst_valid && opcode != OP_NOP) begin
            fma_valid_in <= 1'b1;
            op_a_vec     <= rs1_val;
            op_b_vec     <= (opcode == OP_FADD) ? VEC_ONE  : rs2_val;
            op_c_vec     <= (opcode == OP_FMUL) ? VEC_ZERO : rs3_val;
        end else begin
            fma_valid_in <= 1'b0;
        end
    end

    // Instantiate 16 Parallel FP32 FMA Lanes (32 FLOPs/cycle)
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

    assign core_valid_out = lane_valid[0];
    assign core_res_out   = fma_res_vec;

    // 512-bit Vector Register File Writeback (0..15)
    integer r;
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            for (r = 0; r < 16; r = r + 1)
                vreg[r] <= VEC_ZERO;
        end else begin
            if (load_en && load_addr != 4'd0)
                vreg[load_addr] <= load_data;
            else if (lane_valid[0] && rd_pipe[3] != 4'd0)
                vreg[rd_pipe[3]] <= fma_res_vec;
        end
    end

    // Tie off unused instruction bits cleanly for lint
    wire _unused = &{inst_word[27], inst_word[22], inst_word[17], inst_word[12], inst_word[7:0], 1'b0};

endmodule
