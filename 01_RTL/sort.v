module sort ( // sort contents in best error regFile by selection sort
    input clk,
    input rstn,
    input en,
    input [2:0] num_best_error,
    input [9:0] rdata,
    output reg [2:0] raddr,
    output reg [9:0] wdata,
    output reg [2:0] waddr,
    output reg we,
    output reg re,
    output reg done
);
    
    localparam S_IDLE = 2'd0;
    localparam S_SCAN = 2'd1;
    localparam S_SWAP = 2'd2;

    reg [1:0] state, state_nxt;
    reg [2:0] base_idx, base_idx_nxt;
    reg [2:0] scan_idx, scan_idx_nxt;
    reg [2:0] min_addr, min_addr_nxt;
    reg [9:0] min_data, min_data_nxt;
    reg [9:0] base_data, base_data_nxt;

    always @ (*) begin
        state_nxt       = state;
        base_idx_nxt    = base_idx;
        scan_idx_nxt    = scan_idx;
        min_addr_nxt    = min_addr;
        min_data_nxt    = min_data;
        base_data_nxt   = base_data;
        wdata           = 10'd0;
        waddr           = 3'd0;
        raddr           = 3'd0;
        we              = 1'b0;
        re              = 1'b0;
        done            = 1'b0;
        case (state)
            S_IDLE: begin
                if (en) begin
                    state_nxt       = S_SCAN;
                    base_idx_nxt    = 3'd0;
                    scan_idx_nxt    = 3'd0;
                    min_addr_nxt    = 3'd0;
                    min_data_nxt    = 10'd1023;
                    base_data_nxt   = 10'd0;
                end
            end
            S_SCAN: begin
                if (num_best_error == 3'd1) begin
                    // edge case, no need to sort
                    state_nxt = S_IDLE;
                    done = 1'b1;
                end else begin
                    if (scan_idx == (num_best_error - 3'd1)) begin
                        state_nxt = S_SWAP;
                    end 
                    if (scan_idx == base_idx) begin
                        base_data_nxt = rdata;
                    end
                    scan_idx_nxt = scan_idx + 3'd1;
                    if (rdata < min_data) begin
                        min_data_nxt = rdata;
                        min_addr_nxt = scan_idx;
                    end
                    re = 1'b1;
                    raddr = scan_idx;
                end
            end
            S_SWAP: begin
                if (scan_idx == (num_best_error + 3'd1)) begin
                    if (base_idx == (num_best_error - 3'd1)) begin
                        state_nxt = S_IDLE;
                        done = 1'b1;
                    end else begin
                        state_nxt = S_SCAN;
                    end
                    scan_idx_nxt = base_idx;
                    min_data_nxt = 10'd1023;
                    min_addr_nxt = base_idx;
                    // swap
                    wdata = base_data;
                    waddr = min_addr;
                end else begin // scan_idx == num_best_error
                    state_nxt = S_SWAP;
                    scan_idx_nxt = scan_idx + 3'd1;
                    base_idx_nxt = base_idx + 3'd1;
                    // swap min_data
                    wdata = min_data;
                    waddr = base_idx;
                end
                we = 1'b1;
            end
            default: begin
                state_nxt       = S_IDLE;
                base_idx_nxt    = 3'd0;
                scan_idx_nxt    = 3'd0;
                min_addr_nxt    = 3'd0;
                min_data_nxt    = 10'd1023;
                base_data_nxt   = 10'd0;
                we              = 1'b0;
                re              = 1'b0;
                wdata           = 10'd0;
                waddr           = 3'd0;
                raddr           = 3'd0;
                done            = 1'b0;
            end
        endcase
    end
    always @(posedge clk) begin
        if (!rstn) begin
            state <= S_IDLE;
            base_idx <= 3'd0;
            scan_idx <= 3'd0;
            min_addr <= 3'd0;
            min_data <= 10'd1023;
            base_data <= 10'd0;
        end else begin
            state <= state_nxt;
            base_idx <= base_idx_nxt;
            scan_idx <= scan_idx_nxt;
            min_addr <= min_addr_nxt;
            min_data <= min_data_nxt;
            base_data <= base_data_nxt;
        end
    end
endmodule