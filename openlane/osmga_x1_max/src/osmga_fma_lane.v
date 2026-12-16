`default_nettype none

module osmga_fma_lane (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        valid_in,
    input  wire [31:0] op_a,
    input  wire [31:0] op_b,
    input  wire [31:0] op_c,
    output reg         valid_out,
    output reg  [31:0] res_d
);

    // Stage 1: Unpack IEEE-754 Single-Precision (FP32) fields
    wire        s_a = op_a[31];
    wire [7:0]  e_a = op_a[30:23];
    wire [23:0] m_a = (e_a == 8'd0) ? {1'b0, op_a[22:0]} : {1'b1, op_a[22:0]};

    wire        s_b = op_b[31];
    wire [7:0]  e_b = op_b[30:23];
    wire [23:0] m_b = (e_b == 8'd0) ? {1'b0, op_b[22:0]} : {1'b1, op_b[22:0]};

    wire        s_c = op_c[31];
    wire [7:0]  e_c = op_c[30:23];
    wire [23:0] m_c = (e_c == 8'd0) ? {1'b0, op_c[22:0]} : {1'b1, op_c[22:0]};

    reg        v_s1, s_prod_s1, s_c_s1;
    reg [8:0]  e_prod_s1;
    reg [7:0]  e_c_s1;
    reg [23:0] m_a_s1, m_b_s1, m_c_s1;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_s1 <= 1'b0;
            s_prod_s1 <= 1'b0; s_c_s1 <= 1'b0;
            e_prod_s1 <= 9'd0; e_c_s1 <= 8'd0;
            m_a_s1 <= 24'd0; m_b_s1 <= 24'd0; m_c_s1 <= 24'd0;
        end else begin
            v_s1      <= valid_in;
            s_prod_s1 <= s_a ^ s_b;
            e_prod_s1 <= {1'b0, e_a} + {1'b0, e_b} - 9'd127;
            m_a_s1    <= m_a;
            m_b_s1    <= m_b;
            s_c_s1    <= s_c;
            e_c_s1    <= e_c;
            m_c_s1    <= m_c;
        end
    end

    // Stage 2: 24x24 Mantissa Multiplier & Exponent Alignment
    reg        v_s2, s_prod_s2, s_c_s2;
    reg [8:0]  e_prod_s2;
    reg [7:0]  e_c_s2;
    reg [47:0] prod_m_s2;
    reg [23:0] m_c_s2;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_s2 <= 1'b0;
            s_prod_s2 <= 1'b0; s_c_s2 <= 1'b0;
            e_prod_s2 <= 9'd0; e_c_s2 <= 8'd0;
            prod_m_s2 <= 48'd0; m_c_s2 <= 24'd0;
        end else begin
            v_s2      <= v_s1;
            s_prod_s2 <= s_prod_s1;
            e_prod_s2 <= e_prod_s1;
            prod_m_s2 <= m_a_s1 * m_b_s1;
            s_c_s2    <= s_c_s1;
            e_c_s2    <= e_c_s1;
            m_c_s2    <= m_c_s1;
        end
    end

    // Stage 3: Significand Alignment & Fused Accumulation
    wire [8:0] exp_diff = (e_prod_s2 >= {1'b0, e_c_s2}) ?
                          (e_prod_s2 - {1'b0, e_c_s2}) :
                          ({1'b0, e_c_s2} - e_prod_s2);
    wire [7:0] max_exp  = (e_prod_s2 >= {1'b0, e_c_s2}) ? e_prod_s2[7:0] : e_c_s2;

    wire [47:0] aligned_prod = (e_prod_s2 >= {1'b0, e_c_s2}) ?
                               prod_m_s2 : (prod_m_s2 >> exp_diff[5:0]);
    wire [47:0] aligned_c    = ({1'b0, e_c_s2} > e_prod_s2) ?
                               {1'b0, m_c_s2, 23'd0} : ({1'b0, m_c_s2, 23'd0} >> exp_diff[5:0]);

    reg        v_s3, res_sign_s3;
    reg [7:0]  res_exp_s3;
    reg [48:0] sum_m_s3;

    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            v_s3 <= 1'b0;
            res_sign_s3 <= 1'b0;
            res_exp_s3  <= 8'd0;
            sum_m_s3    <= 49'd0;
        end else begin
            v_s3       <= v_s2;
            res_exp_s3 <= max_exp;
            if (s_prod_s2 == s_c_s2) begin
                res_sign_s3 <= s_prod_s2;
                sum_m_s3    <= {1'b0, aligned_prod} + {1'b0, aligned_c};
            end else if (aligned_prod >= aligned_c) begin
                res_sign_s3 <= s_prod_s2;
                sum_m_s3    <= {1'b0, aligned_prod} - {1'b0, aligned_c};
            end else begin
                res_sign_s3 <= s_c_s2;
                sum_m_s3    <= {1'b0, aligned_c} - {1'b0, aligned_prod};
            end
        end
    end

    // Stage 4: Normalization & IEEE-754 Pack
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            valid_out <= 1'b0;
            res_d     <= 32'd0;
        end else begin
            valid_out <= v_s3;
            if (sum_m_s3[48]) begin
                res_d <= {res_sign_s3, res_exp_s3 + 8'd1, sum_m_s3[47:25]};
            end else if (sum_m_s3[47]) begin
                res_d <= {res_sign_s3, res_exp_s3, sum_m_s3[46:24]};
            end else begin
                res_d <= {res_sign_s3, (res_exp_s3 > 8'd0 ? res_exp_s3 - 8'd1 : 8'd0), sum_m_s3[45:23]};
            end
        end
    end

endmodule
