module corr_update ( // takes in error positions, fetch from LLR regFile, output 2*LLR(error position)
    input clk,
    input rstn,
    input en, 
    input [1:0] test_cnt,
    input [9:0] loc0,
    input [9:0] loc1,
    input [2:0] num_errors, // up to 4 errors, count from 0 to 3 is enough, this is from Chien search
    // regFile (error position) ports
    input [9:0] rdata_err,
    output [1:0] raddr_err,
    // regFile (LLR) ports
    input [7:0] rdata_llr,
    output reg [9:0] raddr_llr,
    // control
    output reg add_back,
    output [7:0] fetched_llr,
    output done
);

    reg [2:0] error_idx, error_idx_nxt; // error update per position, up to 4 + 2 correlation updates
    reg loc0_hit, loc0_hit_nxt, loc1_hit, loc1_hit_nxt;
    wire [1:0] num_test_flip; // also need to consider the flipped number of bits of this test pattern! Since we are updating the base correlation
    wire [2:0] total_flips;

    assign total_flips      = num_errors + num_test_flip;
    assign num_test_flip    = (test_cnt == 2'd2) ? 2'd2 : (test_cnt == 2'd0) ? 2'd0 : 2'd1;
    // if test_cnt == 2'd1, only loc1 is flipped (01)
    // if test_cnt == 2'd0, none are flipped (00)
    // if test_cnt == 2'd2, both loc0 and loc1 are flipped (11)
    // if test_cnt == 2'd3, only loc0 is flipped (10)
    assign done         = (en) ? (error_idx == (total_flips - 1)) : 1'b0; // last update of correlation

    // read from error position regFile
    assign raddr_err    = (en) ? error_idx : 2'd0;

    // read from LLR regFile
    always @ (*) begin
        if (en) begin
            add_back    = 1'b0;
            raddr_llr   = 10'd0;
            if (error_idx < num_errors) raddr_llr = rdata_err; // error positions from Chien
            else if (error_idx < total_flips) begin            // flips from test pattern, need to add back
                case (test_cnt)
                    2'd1: begin raddr_llr = loc1; add_back = loc1_hit; end // 01
                    2'd3: begin raddr_llr = loc0; add_back = loc0_hit; end // 10
                    2'd2: begin // 11
                        raddr_llr = ((total_flips - error_idx) == 3'd2) ? loc0 : loc1; 
                        add_back  = ((total_flips - error_idx) == 3'd2) ? loc0_hit : loc1_hit;
                    end
                    // if test_cnt == 2'd0, won't even enter
                endcase
            end
        end else begin
            raddr_llr   = 10'd0;
            add_back    = 1'b0;
        end
    end
    // REPORT: how to handle the recovery
    // Since I am using the base correlation to update,
    // if there the test pattern flip location == error position found by Chien search,
    // this means the correlation update cancelled out (-2*LLR first, then we should +2*LLR to recover)
    // since from the base view, this means the bit should not be flipped at all
    // the overall latency due to this recovery is still way smaller than recomputing the correlation from scratch

    assign fetched_llr = rdata_llr;
    
    always @ (*) begin
        error_idx_nxt   = error_idx;
        loc0_hit_nxt    = loc0_hit;
        loc1_hit_nxt    = loc1_hit;
        if (en) begin 
            error_idx_nxt = (done) ? 3'd0 : (error_idx + 3'd1);
            if (error_idx < num_errors) begin
                if (raddr_llr == loc0) loc0_hit_nxt = 1'b1;
                if (raddr_llr == loc1) loc1_hit_nxt = 1'b1;
            end
        end
    end

    always @(posedge clk) begin
        if (!rstn) begin
            error_idx   <= 3'd0;
            loc0_hit    <= 1'b0;
            loc1_hit    <= 1'b0;
        end else if (done) begin
            error_idx   <= 3'd0;
            loc0_hit    <= 1'b0;
            loc1_hit    <= 1'b0;
        end else begin
            error_idx   <= error_idx_nxt;
            loc0_hit    <= loc0_hit_nxt;
            loc1_hit    <= loc1_hit_nxt;
        end
    end
endmodule