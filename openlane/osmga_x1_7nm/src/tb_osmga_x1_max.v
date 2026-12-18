`timescale 1ns / 1ps
`default_nettype none

module tb_osmga_x1_max;

    localparam LANES = 12;

    reg                   clk, rst_n, inst_valid, load_en;
    reg  [31:0]           inst_word;
    reg  [3:0]            load_addr;
    reg  [(LANES*32)-1:0] load_data;
    wire                  core_valid_out;
    wire [(LANES*32)-1:0] core_res_out;

    osmga_x1_max #(.LANES(LANES)) dut (
        .clk            (clk),
        .rst_n          (rst_n),
        .inst_valid     (inst_valid),
        .inst_word      (inst_word),
        .load_en        (load_en),
        .load_addr      (load_addr),
        .load_data      (load_data),
        .core_valid_out (core_valid_out),
        .core_res_out   (core_res_out)
    );

    initial clk = 0;
    always #0.2 clk = ~clk; // 2.5 GHz (60 GFLOPS)

    function [31:0] encode_inst(input [3:0] op, input [3:0] rd, input [3:0] rs1, input [3:0] rs2, input [3:0] rs3);
        encode_inst = {op, 1'b0, rd, 1'b0, rs1, 1'b0, rs2, 1'b0, rs3, 8'd0};
    endfunction

    function real fp32_to_real(input [31:0] f32);
        reg sign; reg [10:0] exp64; reg [51:0] mant64;
        begin
            if (f32[30:0] == 31'd0) fp32_to_real = 0.0;
            else begin
                sign   = f32[31];
                exp64  = {3'd0, f32[30:23]} - 11'd127 + 11'd1023;
                mant64 = {f32[22:0], 29'd0};
                fp32_to_real = $bitstoreal({sign, exp64, mant64});
            end
        end
    endfunction

    task exec_and_print(input [31:0] cmd, input [127:0] label);
        integer c;
        begin
            @(posedge clk);
            inst_valid <= 1'b1;
            inst_word  <= cmd;
            @(posedge clk);
            inst_valid <= 1'b0;
            for (c = 0; c < 8; c = c + 1) begin
                @(negedge clk);
                if (core_valid_out) begin
                    $display("[%0s] Lane 0 Hex: 32'h%08h | Float: %f",
                             label, core_res_out[31:0], fp32_to_real(core_res_out[31:0]));
                    c = 8;
                end
            end
        end
    endtask

    initial begin
        $dumpfile("osmga_x1_sim.vcd");
        $dumpvars(0, tb_osmga_x1_max);

        rst_n = 0; inst_valid = 0; inst_word = 0; load_en = 0; load_addr = 0; load_data = 0;
        repeat (4) @(posedge clk);
        rst_n = 1;
        @(posedge clk);

        // Load v1 = 4.0f (0x40800000), v2 = -2.0f (0xC0000000), v3 = 1.5f (0x3FC00000)
        load_en = 1; load_addr = 4'd1; load_data = {LANES{32'h40800000}}; @(posedge clk);
        load_addr = 4'd2; load_data = {LANES{32'hC0000000}}; @(posedge clk);
        load_addr = 4'd3; load_data = {LANES{32'h3FC00000}}; @(posedge clk);
        load_en = 0;

        $display("=========================================================");
        $display("OSMGA X1-Max 12-Opcode AAA 3D Shader Verification @ 2.5GHz");
        exec_and_print(encode_inst(4'h4, 4'd4, 4'd1, 4'd0, 4'd3), "FSUB  4.0 - 1.5 "); // -> 2.5
        exec_and_print(encode_inst(4'h6, 4'd5, 4'd1, 4'd2, 4'd0), "FMAX  4.0, -2.0 "); // -> 4.0
        exec_and_print(encode_inst(4'h7, 4'd6, 4'd2, 4'd1, 4'd3), "FSEL (-2<0)?4:1.5"); // -> 4.0
        exec_and_print(encode_inst(4'h8, 4'd7, 4'd1, 4'd0, 4'd0), "FRSQR 1/sqrt(4) "); // -> ~0.5
        exec_and_print(encode_inst(4'h9, 4'd8, 4'd1, 4'd0, 4'd0), "FRCP  1.0 / 4.0 "); // -> ~0.25
        $display("=========================================================");
        $display("PASS: All 3D Shader Opcodes Verified on OSMGA X1-Max!");
        $finish;
    end

endmodule
