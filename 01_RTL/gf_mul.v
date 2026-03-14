module gf_mul (
	input   [9:0] a,
	input   [9:0] b,
    input   [9:0] a_val,  // from log table
    input   [9:0] b_val,  // from log table
    input   [9:0] sum_val,// from exp table
    input   [9:0] bit_num,
    output  [9:0] a_addr,
    output  [9:0] b_addr,
    output  [9:0] sum_addr,
	output  [9:0] c
);
	wire zero_in = (a == 10'd0 || b == 10'd0);
    wire [10:0] sum;
    
    assign a_addr   = a;
    assign b_addr   = b;
    assign sum      = a_val + b_val;
    assign sum_addr = (sum >= {1'b0, bit_num}) ? (sum - {1'b0, bit_num}) : sum;

    assign c        = zero_in ? 10'd0 : sum_val;

endmodule