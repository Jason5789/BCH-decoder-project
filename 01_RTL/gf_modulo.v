module gf_modulo(
    input  [13:0] raw_value,   // input value (up to 14 bits)
    input  [9:0]  modulus,     // must be 2^m - 1 (63,255,1023)
    input  [3:0]  m_bits,      // m (6,8,10)
    output [9:0]  result
);
    wire [13:0] mask        = (14'b1 << m_bits) - 14'b1;
    wire [13:0] lower_wide  = raw_value & mask;
    wire [13:0] upper_wide  = raw_value >> m_bits;
    wire [13:0] sum         = lower_wide + upper_wide; 
    wire [13:0] sum_minus_mod = sum - modulus;
    assign result           = (sum >= {4'd0, modulus}) ? sum_minus_mod[9:0] : sum[9:0];

endmodule