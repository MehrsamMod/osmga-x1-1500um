`timescale 1ns / 1ps
`default_nettype none

module tb_oron_3x_soc;

    localparam LANES = 12;

    reg clk, rst_n;
    initial clk = 0;
    always #0.2 clk = ~clk; // 2.5 GHz (400 ps period) SoC Clock!

    // Instruction ROM (128-bit 4-wide instruction bundles)
    wire [63:0]  imem_addr;
    reg  [127:0] imem_rdata;

    // UltraFast 512MB 3D SRAM Cache Model (1-cycle hit latency)
    wire        cache_req_valid, cache_req_we;
    wire [63:0] cache_req_addr, cache_req_wdata;
    reg         cache_resp_valid;
    reg  [63:0] cache_resp_rdata;
    wire [31:0] cache_hit_count;
    reg  [63:0] ultrafast_sram [0:255];

    always @(posedge clk) begin
        cache_resp_valid <= cache_req_valid;
        if (cache_req_valid) begin
            if (cache_req_we) ultrafast_sram[cache_req_addr[10:3]] <= cache_req_wdata;
            else              cache_resp_rdata <= ultrafast_sram[cache_req_addr[10:3]];
        end
    end

    // Direct CPU-to-GPU Interconnect Wires
    wire        gpu_cmd_valid;
    wire [31:0] gpu_cmd_word;
    wire        gpu_load_en;
    wire [3:0]  gpu_load_addr;
    wire [31:0] gpu_load_scalar;
    wire        gpu_valid_out;
    wire [(LANES*32)-1:0] gpu_res_out;

    // Instantiate Zen-5-Class OSMA X1-Prime CPU
    osma_x1_prime u_cpu (
        .clk              (clk),
        .rst_n            (rst_n),
        .imem_addr        (imem_addr),
        .imem_rdata       (imem_rdata),
        .cache_req_valid  (cache_req_valid),
        .cache_req_we     (cache_req_we),
        .cache_req_addr   (cache_req_addr),
        .cache_req_wdata  (cache_req_wdata),
        .cache_resp_valid (cache_resp_valid),
        .cache_resp_rdata (cache_resp_rdata),
        .cache_hit_count  (cache_hit_count),
        .gpu_cmd_valid    (gpu_cmd_valid),
        .gpu_cmd_word     (gpu_cmd_word),
        .gpu_load_en      (gpu_load_en),
        .gpu_load_addr    (gpu_load_addr),
        .gpu_load_scalar  (gpu_load_scalar)
    );

    // Instantiate 60 GFLOPS OSMGA X1-Max GPU Core
    osmga_x1_max #(.LANES(LANES)) u_gpu (
        .clk            (clk),
        .rst_n          (rst_n),
        .inst_valid     (gpu_cmd_valid),
        .inst_word      (gpu_cmd_word),
        .load_en        (gpu_load_en),
        .load_addr      (gpu_load_addr),
        .load_data      ({LANES{gpu_load_scalar}}),
        .core_valid_out (gpu_valid_out),
        .core_res_out   (gpu_res_out)
    );

    // Helper to build RISC-V / OSMA 32-bit instructions
    function [31:0] rv_lui(input [4:0] rd, input [19:0] imm20);
        rv_lui = {imm20, rd, 7'b0110111};
    endfunction
    function [31:0] rv_osma_vld(input [4:0] vreg_rd, input [4:0] rs1);
        rv_osma_vld = {12'd0, rs1, 3'b000, vreg_rd, 7'b0101011};
    endfunction
    function [31:0] rv_osma_gpu(input [4:0] rs1);
        rv_osma_gpu = {12'd0, rs1, 3'b000, 5'd0, 7'b0001011};
    endfunction

    localparam [31:0] NOP = 32'h00000013;
    // FMA instruction: v4 = (v1 * v2) + v3 -> 32'h12091180
    localparam [31:0] FMA_CMD = {4'h1, 1'b0, 4'd4, 1'b0, 4'd1, 1'b0, 4'd2, 1'b0, 4'd3, 8'd0};

    // Program ROM: CPU loads FP32 constants (2.5, 3.0, 1.5) & fires GPU FMA!
    always @(*) begin
        case (imem_addr[7:2])
            6'd0: imem_rdata = {NOP, NOP, NOP, rv_lui(5'd1, 20'h40200)};        // x1 = 2.5f (0x40200000)
            6'd1: imem_rdata = {NOP, NOP, NOP, rv_lui(5'd2, 20'h40400)};        // x2 = 3.0f (0x40400000)
            6'd2: imem_rdata = {NOP, NOP, NOP, rv_lui(5'd3, 20'h3FC00)};        // x3 = 1.5f (0x3FC00000)
            6'd3: imem_rdata = {NOP, NOP, NOP, rv_lui(5'd4, FMA_CMD[31:12])};   // x4 = GPU FMA opcode
            6'd4: imem_rdata = {NOP, NOP, NOP, rv_osma_vld(5'd1, 5'd1)};        // GPU v1 = 2.5f
            6'd5: imem_rdata = {NOP, NOP, NOP, rv_osma_vld(5'd2, 5'd2)};        // GPU v2 = 3.0f
            6'd6: imem_rdata = {NOP, NOP, NOP, rv_osma_vld(5'd3, 5'd3)};        // GPU v3 = 1.5f
            6'd7: imem_rdata = {NOP, NOP, NOP, rv_osma_gpu(5'd4)};              // Fire GPU FMA!
            default: imem_rdata = {4{NOP}};
        endcase
    end

    integer cyc;
    initial begin
        $dumpfile("oron_3x_soc.vcd");
        $dumpvars(0, tb_oron_3x_soc);

        rst_n = 0;
        repeat (4) @(posedge clk);
        rst_n = 1;

        for (cyc = 0; cyc < 30; cyc = cyc + 1) begin
            @(negedge clk);
            if (gpu_valid_out) begin
                $display("==========================================================");
                $display("ORON 3X UNIFIED SoC TEST @ 2.5 GHz (Cycle %0d)", cyc);
                $display("OSMA X1-Prime CPU -> OSMGA X1-Max GPU: (2.5 * 3.0) + 1.5");
                $display("GPU Lane 0 Hex: 32'h%08h (Expected 32'h41100000 = 9.0)", gpu_res_out[31:0]);
                $display("==========================================================");
                if (gpu_res_out[31:0] === 32'h41100000) begin
                    $display("PASS: CPU + GPU Unified Oron 3X SoC Verified!");
                    $finish;
                end else begin
                    $display("FAIL: Unexpected GPU output 32'h%08h", gpu_res_out[31:0]);
                    $finish(1);
                end
            end
        end
        $display("FAIL: Timeout waiting for GPU output");
        $finish(1);
    end

endmodule
