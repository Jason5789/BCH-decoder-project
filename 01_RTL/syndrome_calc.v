module syndrome_calc(
	input   clk,
	input   rstn,
	input   en,
	input   mode,
	input   [9:0] bit_num,
    input   [1:0] code,
	input   [63:0] in,
    // gf_mul ports
    input   [39:0] mul_in,
    output  [39:0] mul_out_a,
    output  [39:0] mul_out_b,
    // regFile ports (syndrome regFile)
    input   [39:0] rdata,       // {rdata_3, rdata_2, rdata_1, rdata_0}, each 10 bits,total 40 bits
    output  reg  [3:0] we,
    output  reg   re,
    output  [11:0] raddr,       // {raddr_3, raddr_2, raddr_1, raddr_0}, each 3 bits, total 12 bits
    output  [11:0] waddr,       // {waddr_3, waddr_2, waddr_1, waddr_0}, each 3 bits, total 12 bits
    output  [39:0] wdata,       // {wdata_3, wdata_2, wdata_1, wdata_0}, each 10 bits,total 40 bits
    // regFile ports (LLR regFile)
    output  we_llr,
    output  [9:0] waddr_llr,
    output  [7:0] wdata_llr,
    // update correlation
    output  we_corr,
    output  [8:0] wdata_corr,
    // output the two most unreliable bit locations
    output  [9:0] loc0,
    output  [9:0] loc1,
    // control
    output  all_synd_zero,
	output  ready,
    output  mul,
	output  done
);

    localparam S_IDLE = 2'd0;
    localparam S_READ = 2'd1;
    localparam S_FETCH = 2'd2;
    localparam S_DONE = 2'd3;

    reg [1:0] state, state_nxt;
    reg ready_r, ready_r_nxt;
    reg done_r, done_r_nxt;

	wire [5:0] base_idx;

    wire llr_sign;
    wire last_fetch;    // last fetch of codeword
    wire last_counter;
    wire dc; // don't care

    reg [2:0] counter, counter_nxt;             // LLR counter
    reg [6:0] fetch_counter, fetch_counter_nxt; // codeword fetch counter
    reg group, group_nxt;                       // 0: group (syndrome 0, 1, 2, 3), 1: group 2 (syndrome 4, 5, 6, 7)

    wire [2:0] addr_offset;
    assign addr_offset = group ? 3'd4 : 3'd0;

    assign last_fetch       = (fetch_counter == bit_num[9:3]); 
    assign last_counter     = (&counter);                   
	assign base_idx         = 6'd63 - (counter[2:0] << 3);      // for hard decision, we only need to know its sign
	assign llr_sign         = in[base_idx];

    // code = 1, 2: 4 syndromes
    wire [9:0] alpha_0 = 10'd2;
    wire [9:0] alpha_1 = 10'd4;
    wire [9:0] alpha_2 = 10'd8;
    wire [9:0] alpha_3 = 10'd16;
    // code = 3: 8 syndromes
    wire [9:0] alpha_4 = 10'd32;
    wire [9:0] alpha_5 = 10'd64;
    wire [9:0] alpha_6 = 10'd128;
    wire [9:0] alpha_7 = 10'd256;

    assign waddr   = {(3'd3 + addr_offset), (3'd2 + addr_offset), (3'd1 + addr_offset), (3'd0 + addr_offset)};
    assign wdata   = {mul_in[39:30] ^ {9'd0, llr_sign}, mul_in[29:20] ^ {9'd0, llr_sign}, mul_in[19:10] ^ {9'd0, llr_sign}, mul_in[9:0] ^ {9'd0, llr_sign}};

    assign mul_out_a = (group) ? {alpha_7, alpha_6, alpha_5, alpha_4} : {alpha_3, alpha_2, alpha_1, alpha_0};
    assign mul_out_b = {rdata[39:30], rdata[29:20], rdata[19:10], rdata[9:0]};

    // read from regfile
    assign raddr    = {(3'd3 + addr_offset), (3'd2 + addr_offset), (3'd1 + addr_offset), (3'd0 + addr_offset)};

    // assign ready    = en & (counter == 3'd0) & (!group);    // ready signal (data recieved at clk neg edge)
    assign ready    = ready_r;
    assign done     = done_r;

    // done should also consider code, because for code = 3, during the last fetch, we need to wait for the second group to be updated
    // other cases won't matter because there is no group toggling, so we don't care the group signal
    assign mul      = (en & !dc) ? 1'b1 : 1'b0;
    assign dc       = (fetch_counter == 7'd0) & (counter == 3'd0);  // no matter which group, as long as fetch_counter and counter are 0, it's don't care
    always @ (*) begin
        if (code == 2'd3) begin // group will only be updated when en is high
            group_nxt = (last_counter) ? ~group : group;
        end else begin
            group_nxt = group;
        end
    end

    always @ (*) begin 
        state_nxt       = state;
        done_r_nxt      = 1'b0;
        ready_r_nxt     = 1'b0;
        re              = 1'b0;
        we              = 4'b0000;
        counter_nxt     = counter;
        fetch_counter_nxt = fetch_counter;
        case (state) 
            S_IDLE: begin
                if (en) begin
                    state_nxt   = S_READ;
                    ready_r_nxt = 1'b1;
                end else begin
                    state_nxt   = S_IDLE;
                    ready_r_nxt = 1'b0;
                end
            end
            S_READ: begin
                if (ready_r) state_nxt = S_FETCH;
                else         state_nxt = S_READ;
            end
            S_FETCH: begin
                re              = (!dc) ? 1'b1 : 1'b0;
                we              = (!dc) ? 4'b1111 : 4'b0000;
                counter_nxt     = (last_counter) ? 3'd0 : counter + 3'd1;
                
                // state transition conditions   
                if (code == 2'd3) begin 
                    if (last_counter) begin
                        // check group
                        if (group) begin // fetch next idata and switch to read state
                            fetch_counter_nxt = fetch_counter + 7'd1;
                            state_nxt         = (last_fetch) ? S_DONE : S_READ;
                            done_r_nxt        = (last_fetch) ? 1'b1   : 1'b0;
                            ready_r_nxt       = (last_fetch) ? 1'b0   : 1'b1;
                        end
                    end else state_nxt = S_FETCH;
                end else begin // no need to consider group as there is only one
                    if (last_counter) begin
                        fetch_counter_nxt     = fetch_counter + 7'd1;
                        state_nxt             = (last_fetch) ? S_DONE : S_READ;
                        done_r_nxt            = (last_fetch) ? 1'b1   : 1'b0;
                        ready_r_nxt           = (last_fetch) ? 1'b0   : 1'b1;
                    end else state_nxt = S_FETCH;
                end
            end
            S_DONE: begin
                state_nxt = S_IDLE;
            end
            default: begin
                state_nxt = S_IDLE;
                counter_nxt = 3'd0;
                fetch_counter_nxt = 7'd0;
                ready_r_nxt = 1'b0;
                done_r_nxt = 1'b0;
                re = 1'b0;
                we = 4'b0000;
            end
        endcase
    end
    
	always @(posedge clk) begin
		if (!rstn) begin
            counter         <= 3'd0;
            fetch_counter   <= 7'd0;
            group           <= 1'b0;
            state           <= S_IDLE;
            ready_r         <= 1'b0;
            done_r          <= 1'b0;
		end else if (en) begin
            counter         <= counter_nxt;
            fetch_counter   <= fetch_counter_nxt;
            group           <= group_nxt;
            state           <= state_nxt;
            ready_r         <= ready_r_nxt;
            done_r          <= done_r_nxt;
		end else begin
            counter         <= 3'd0;
            fetch_counter   <= 7'd0;
            group           <= 1'b0;
            state           <= S_IDLE;
            ready_r         <= 1'b0;
            done_r          <= 1'b0;
		end
	end

    reg  all_synd_zero_r, all_synd_zero_r_nxt;
    wire synd_zero;
    assign synd_zero        = !(|wdata);
    assign all_synd_zero    = all_synd_zero_r;
    always @ (*) begin
        all_synd_zero_r_nxt = all_synd_zero_r;
        if (last_fetch & last_counter) begin
            if (!group) begin                   // if it's group 0  
                all_synd_zero_r_nxt = synd_zero;
            end else begin                      // if it's group 1
                all_synd_zero_r_nxt = all_synd_zero_r & synd_zero;
            end
        end
    end

    always @(posedge clk) begin
        if (!rstn) begin
            all_synd_zero_r <= 1'b0;
        end else if (en) begin // reset at the beginning of each codeword (syndrome calculation)
            all_synd_zero_r <= all_synd_zero_r_nxt;
        end else begin
            all_synd_zero_r <= 1'b0;
        end
    end
  
    // ---------------------------------------------------------------------------
    // SOFT-DECISION
    // ---------------------------------------------------------------------------
    // reliability evaluation
    reg [9:0] loc_0, loc_0_nxt;
    reg [9:0] loc_1, loc_1_nxt;
    reg [7:0] val_0, val_0_nxt;
    reg [7:0] val_1, val_1_nxt;
    // LLR at loc_0 < LLR at loc_1
    wire [9:0] idx;
    wire [7:0] llr_val, llr_val_abs;
    assign idx          = bit_num - {fetch_counter, counter}; // the real index of the bit in codeword
    assign llr_val      = in[base_idx -: 8]; 
    assign llr_val_abs  = (llr_val[7]) ? (~llr_val + 8'd1) : llr_val;

    wire eval_en;
    assign eval_en      = en & !dc & mode & (!group) & (state == S_FETCH); // only requires 8 cycles to evaluate, and only do this at group 0, because, group 1 will be the same idx iteration!
    // with gating
    always @ (*) begin
        loc_0_nxt = loc_0;
        loc_1_nxt = loc_1;
        val_0_nxt = val_0;
        val_1_nxt = val_1;
        if (eval_en) begin
            if (llr_val_abs < val_0) begin
                loc_1_nxt = loc_0;
                val_1_nxt = val_0;
                loc_0_nxt = idx;
                val_0_nxt = llr_val_abs;
            end else if (llr_val_abs < val_1) begin 
                loc_1_nxt = idx;
                val_1_nxt = llr_val_abs;
            end
        end
    end
    
    assign loc0 = loc_0;
    assign loc1 = loc_1;

    // LLR storage (store LLR(i) * (1 - 2 * c(i))), c(i) == sign,
    // so if c(i) == 1, then sllr = -LLR(i), otherwise sllr = LLR(i)
    assign we_llr       = eval_en;
    assign waddr_llr    = idx;
    wire [7:0] sllr; // llr to be sigmad (summed)
    assign sllr         = (llr_sign) ? (~llr_val + 8'd1) : llr_val;
    assign wdata_llr    = sllr; // write to LLR regFile
    // write to correlation regFile

    // update correlation
    assign we_corr       = eval_en;
    assign wdata_corr    = {1'b0, sllr};
    
    always @(posedge clk) begin
        if (!rstn) begin
            loc_0 <= 10'd0;
            loc_1 <= 10'd0;
            val_0 <= 8'd128;  // initialize to max value so first LLR will be captured
            val_1 <= 8'd128;  // initialize to max value so first LLR will be captured
        end else if (en & dc & mode) begin // reset for next test pattern, use the dc cycle to reset (now it stays throughout the entire process for a codeword)
            loc_0 <= 10'd0;
            loc_1 <= 10'd0;
            val_0 <= 8'd128;
            val_1 <= 8'd128;
        end else if (eval_en) begin
            loc_0 <= loc_0_nxt;
            loc_1 <= loc_1_nxt;
            val_0 <= val_0_nxt;
            val_1 <= val_1_nxt;
        end
    end

`ifdef DEBUG
// Debug print of final two minimum LLR locations and values when syndrome_calc is done
always @(posedge clk) begin
    if (!rstn) begin
        // no-op
    end else if (done) begin
        $display("[Syndrome] time=%0t DONE: Final two minimum LLR values:", $time);
        $display("[Syndrome]   loc_0 = %0d, val_0 = %0d", loc_0, val_0);
        $display("[Syndrome]   loc_1 = %0d, val_1 = %0d", loc_1, val_1);
    end
end
`endif

endmodule