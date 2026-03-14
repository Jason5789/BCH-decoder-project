module store_best (
    input clk,
    input rstn,
    input en,
    input [2:0] num_errors, // from Chien search (the found number of errors (roots))
    input [9:0] loc0,
    input [9:0] loc1,
    input [1:0] test_cnt,
    // regFile ports (error position regFile)
    input [9:0] rdata,
    output [2:0] raddr,
    // regFile ports (final error position regFile)
    output reg we,
    output reg [9:0] wdata,
    output [2:0] waddr,
    // control
    output [2:0] num_best_error, // number of best errors found
    output done
);

    reg [2:0] counter, counter_nxt; // up to 6 cycles, always marching
    reg [2:0] write_idx, write_idx_nxt;
    reg loc0_hit, loc0_hit_nxt, loc1_hit, loc1_hit_nxt;

    wire [1:0] num_test_flip;
    wire [2:0] total_flips;

    assign num_test_flip    = (test_cnt == 2'd2) ? 2'd2 : (test_cnt == 2'd0) ? 2'd0 : 2'd1;
    assign total_flips      = num_errors + num_test_flip;
    assign done             = (en) ? (counter == (total_flips - 1)) : 1'b0;
    assign waddr            = write_idx;
    assign raddr            = (counter < num_errors) ? counter : 3'd0; // after exceeding num_errors, we will write to best_error regFile with the loc
    assign num_best_error   = write_idx + 3'd1; // +1 because write_idx starts at 0

    // if it is found duplicate, then don't march write_idx
    always @ (*) begin
        loc0_hit_nxt        = loc0_hit;
        loc1_hit_nxt        = loc1_hit;
        write_idx_nxt       = write_idx;
        wdata               = 10'd0;
        we                  = 1'b0;
        if (en) begin
            if (counter < num_errors) begin  // iterate through error positions
                case (test_cnt)
                    2'd1: begin 
                        if (rdata == loc1) begin                  // means there is a duplicate, they cancel out in final result
                            loc1_hit_nxt    = 1'b1;     
                        end else begin                            
                            we              = 1'b1;               // write to best_error regFile
                            wdata           = rdata;
                            write_idx_nxt   = write_idx + 3'd1;   // march write_idx
                        end
                    end
                    2'd3: begin
                        if (rdata == loc0) begin
                            loc0_hit_nxt    = 1'b1;
                        end else begin
                            we              = 1'b1; // write to final error position regFile
                            wdata           = rdata;
                            write_idx_nxt   = write_idx + 3'd1; // march write_idx
                        end
                    end
                    2'd2: begin // mask: (11)
                        if (rdata == loc0) loc0_hit_nxt = 1'b1;     // if the error position matches loc0
                        else if (rdata == loc1) loc1_hit_nxt = 1'b1;// if the error position matches loc1
                        else begin
                            we              = 1'b1;
                            wdata           = rdata;
                            write_idx_nxt   = write_idx + 3'd1; // march write_idx
                        end
                    end
                    2'd0: begin // mask: (00)
                        we                  = 1'b1;
                        wdata               = rdata;
                        write_idx_nxt       = write_idx + 3'd1; // march write_idx
                    end
                endcase
            end else if (counter < total_flips) begin // TODO: this may not be sorted
                case (test_cnt)
                    2'd1: begin
                        if (~loc1_hit) begin
                            we = 1'b1;
                            wdata = loc1;
                            write_idx_nxt = write_idx + 3'd1; // march write_idx
                        end
                    end
                    2'd3: begin
                        if (~loc0_hit) begin
                            we = 1'b1;
                            wdata = loc0;
                            write_idx_nxt = write_idx + 3'd1; // march write_idx
                        end
                    end
                    2'd2: begin  // flipped two bits
                        if ((total_flips - counter) == 3'd2) begin // check loc0
                            if (~loc0_hit) begin
                                we = 1'b1;
                                wdata = loc0;
                                write_idx_nxt = write_idx + 3'd1; // march write_idx
                            end
                        end else if ((total_flips - counter) == 3'd1) begin // check loc1
                            if (~loc1_hit) begin
                                we = 1'b1;
                                wdata = loc1;
                                write_idx_nxt = write_idx + 3'd1; // march write_idx
                            end
                        end
                    end
                endcase
            end
        end
    end

    always @ (*) begin
        counter_nxt = counter;
        if (en) counter_nxt = counter + 3'd1;
    end

    always @(posedge clk) begin
        if (!rstn) begin
            counter <= 3'd0;
            write_idx <= 3'd0;
            loc0_hit <= 1'b0;
            loc1_hit <= 1'b0;
        end else if (done) begin
            counter <= 3'd0;
            write_idx <= 3'd0;
            loc0_hit <= 1'b0;
            loc1_hit <= 1'b0;
        end else begin
            counter <= counter_nxt;
            write_idx <= write_idx_nxt;
            loc0_hit <= loc0_hit_nxt;
            loc1_hit <= loc1_hit_nxt;
        end
    end

endmodule