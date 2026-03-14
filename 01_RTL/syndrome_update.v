module syndrome_update ( // update syndrome regfile
    input clk,
    input rstn,
    input en,
    input [1:0] code,
    input [9:0] loc0,
    input [9:0] loc1,
    input [1:0] test_cnt,
    // regFile ports (syndrome regFile)
    input [9:0] rdata,
    output [2:0] raddr,
    output [2:0] waddr,
    output [9:0] wdata,
    // control
    output done
);
    wire [2:0]  syndrome_max_idx;
    wire [13:0] raw_value;
    wire [9:0]  modulus;
    wire [3:0]  m_bits;
    wire [9:0]  sel_loc;
    wire [3:0]  syndrome_idx_ext;
    wire [9:0]  lut_in, lut_out; // has internal LUT
    
    reg  [2:0]  syndrome_idx, syndrome_idx_nxt; // iterate through all syndromes, since this is not the bottleneck, we will do it one by one
 
    assign syndrome_idx_ext = {1'b0, syndrome_idx};
    assign syndrome_max_idx = (code == 2'd1) | (code == 2'd2) ? 3'd3 : 3'd7;
    assign modulus          = (code == 2'd1) ? 10'd63 : (code == 2'd2) ? 10'd255 : 10'd1023;
    assign m_bits           = (code == 2'd1) ? 4'd6 : (code == 2'd2) ? 4'd8 : 4'd10;
    assign sel_loc          = (test_cnt == 2'd0) ? loc1 : (test_cnt == 2'd1) ? loc0 : loc1;
    assign raw_value        = (syndrome_idx_ext + 4'd1) * sel_loc;
    
    gf_modulo u_gf_modulo(
        .raw_value(raw_value),
        .modulus(modulus),
        .m_bits(m_bits),
        .result(lut_in)
    );

    GF_EXP exp_rom (
        .addr(lut_in),
        .code(code),
        .gf_exp(lut_out)
    );

    assign raddr = syndrome_idx;
    assign wdata = lut_out ^ rdata;
    assign waddr = syndrome_idx; // write back to syndrome regFile
    
    // fetch from LUT
    assign done = (syndrome_idx == syndrome_max_idx); // processing last syndrome
    always @ (*) begin
        syndrome_idx_nxt            = syndrome_idx;
        if (en) syndrome_idx_nxt    = (done) ? 3'd0 : syndrome_idx + 3'd1;
    end

    always @(posedge clk) begin
        if (!rstn) begin
            syndrome_idx <= 3'd0;
        end else if (done) begin
            syndrome_idx <= 3'd0;
        end else begin
            syndrome_idx <= syndrome_idx_nxt;
        end
    end
endmodule