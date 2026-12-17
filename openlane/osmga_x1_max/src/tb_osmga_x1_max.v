`timescale 1ns / 1ps
`default_nettype none

module tb_osmga_x1_max;

    localparam LANES = 12;

    reg                   clk;
    reg                   rst_n;
    reg                   inst_valid;
    reg  [31:0]           inst_word;
    reg                   load_en;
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
    always #5 clk = ~clk;

    function [31:0] encode_inst(
        input [3:0] op,
        input [3:0] rd,
        input [3:0] rs1,
        input [3:0] rs2,
        input [3:0] rs3
    );
        begin
            encode_inst = {op, 1'b0, rd, 1'b0, rs1, 1'b0, rs2, 1'b0, rs3, 8'd0};
        end
    endfunction

    integer i;
    initial begin
        $dumpfile("osmga_x1_sim.vcd");
        $dumpvars(0, tb_osmga_x1_max);

        rst_n = 0; inst_valid = 0; inst_word = 32'd0;
        load_en = 0; load_addr = 4'd0; load_data = {(LANES*32){1'b0}};
        #25;
        rst_n = 1;
        @(posedge clk);

        // Load v1 = 2.5f (32'h40200000), v2 = 3.0f (32'h40400000), v3 = 1.5f (32'h3FC00000)
        load_en = 1; load_addr = 4'd1; load_data = {LANES{32'h40200000}};
        @(posedge clk);
        load_addr = 4'd2; load_data = {LANES{32'h40400000}};
        @(posedge clk);
        load_addr = 4'd3; load_data = {LANES{32'h3FC00000}};
        @(posedge clk);
        load_en = 0;

        // Run OP_FMA: v4 = (v1 * v2) + v3 = (2.5 * 3.0) + 1.5 = 9.0 (32'h41100000)
        inst_valid = 1;
        inst_word  = encode_inst(4'h1, 4'd4, 4'd1, 4'd2, 4'd3);
        @(posedge clk);
        inst_valid = 0;

        wait(core_valid_out == 1'b1);
        @(negedge clk);

        $display("=========================================================");
        $display("OSMGA X1-Max FMA Test: D = (2.5 * 3.0) + 1.5 = 9.0");
        for (i = 0; i < LANES; i = i + 1) begin
            $display("Lane %2d Output Hex: 32'h%08h | Float: %f",
                     i, core_res_out[i*32 +: 32], $bitstoshortreal(core_res_out[i*32 +: 32]));
        end
        $display("=========================================================");

        if (core_res_out[31:0] !== 32'h41100000) begin
            $display("FAIL: Expected 32'h41100000, got 32'h%08h", core_res_out[31:0]);
            $finish(1);
        end else begin
            $display("PASS: All 12 OSMGA X1-Max FMA lanes computed 9.0 accurately!");
        end

        #20;
        $finish;
    end

endmodule
