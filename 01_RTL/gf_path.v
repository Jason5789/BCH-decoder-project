module gf_path (
    input  [9:0]  a, b,
    input  [2:0]  func, // 001: multiplier, 010: use inv, 100: use alpha
    input  [1:0]  code,
    input  [9:0]  bit_num,
    output [9:0]  c
);
    wire [9:0] a_val, b_val, exp_val;
    wire [9:0] inv_addr;
    wire use_inv    = func[1];
    wire use_alpha  = func[2];
    wire use_mul    = func[0];
    assign inv_addr = (a_val == 10'd0) ? 10'd0 : (bit_num - a_val);

    wire [9:0] a_addr, b_addr, sum_addr;
    wire [9:0] c_mul;

    // one-hot shallow select logic (prevent nested ternaries)
    // exp ROM address select (inv or alpha or mul)
    wire [9:0] addr_exp_inv     = inv_addr  & {10{use_inv}};
    wire [9:0] addr_exp_alpha   = a         & {10{use_alpha}};
    wire [9:0] addr_exp_mul     = sum_addr  & {10{use_mul}};
    wire [9:0] addr_exp_sel     = (addr_exp_inv | addr_exp_alpha | addr_exp_mul);

    // log ROM 1 address select (inv or mul)
    wire [9:0] addr_log_a_inv   = a         & {10{use_inv}};
    wire [9:0] addr_log_a_mul   = a_addr    & {10{use_mul}};
    wire [9:0] addr_log_a_sel   = (addr_log_a_inv | addr_log_a_mul);

    // log ROM 2 address select (mul)
    wire [9:0] addr_log_b_sel   = b_addr    & {10{use_mul}};

    gf_mul u_mul (
        .a(a), 
        .b(b),
        .a_val(a_val), 
        .b_val(b_val), 
        .sum_val(exp_val),
        .bit_num(bit_num),
        .a_addr(a_addr), 
        .b_addr(b_addr), 
        .sum_addr(sum_addr),
        .c(c_mul)
    );
    GF_EXP exp_rom (
        .addr(addr_exp_sel),
        .code(code),
        .gf_exp(exp_val)
    );
    GF_LOG log_rom1 (
        .addr(addr_log_a_sel), 
        .code(code), 
        .gf_log(a_val)
    );
    GF_LOG log_rom2 (
        .addr(addr_log_b_sel), 
        .code(code), 
        .gf_log(b_val)
    );

    assign c = use_mul      ? c_mul :
               use_inv      ? exp_val :
               use_alpha    ? exp_val : 10'd0;
endmodule