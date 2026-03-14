module berlekamp_massey(
	input   clk,
	input   rstn,
	input   en,
	input   [1:0] code,
    // gf_mul
	input   [9:0] mul_in,
	output  [9:0] mul_out_a,
	output  [9:0] mul_out_b,
    // LUT ports
    input   [9:0] lut_in,		    // inverted value from LUT
	output  [9:0] lut_out, 	        // output value for LUT
    // regFile ports
    input   [9:0] rdata,
    output  re,
    output  [2:0] raddr,
    // sigma coefficients
	output  [9:0] sigma1,            // sigma[1] coefficient
	output  [9:0] sigma2,            // sigma[2] coefficient
	output  [9:0] sigma3,            // sigma[3] coefficient
	output  [9:0] sigma4,            // sigma[4] coefficient
	output  [2:0] degree,            // degree of error locator polynomial (1-4)
    // control
	output reg done,
    output reg mul,
    output reg inv
);

	localparam BM_IDLE  	= 3'd0;
	localparam BM_INIT  	= 3'd1;
	localparam BM_DISC  	= 3'd2;
	localparam BM_CHECK 	= 3'd3;
	localparam BM_INV     	= 3'd4;
    localparam BM_COEF    	= 3'd5;
    localparam BM_UPDATE  	= 3'd6;
    localparam BM_DONE    	= 3'd7;

	reg [2:0] state, state_nxt;

    // sigma coefficients
    reg [9:0] sigma     [0:4];
    reg [9:0] sigma_nxt [0:4];

    // backup polynomial coefficients
    reg [9:0] prev_sigma        [0:4];
    reg [9:0] prev_sigma_nxt    [0:4];

    // temp polynomial coefficients
    reg [9:0] temp_sigma        [0:4];
    reg [9:0] temp_sigma_nxt    [0:4];

    wire [3:0] max_iter;                       // outer loop
    assign max_iter = (&code) ? 4'd7 : 4'd3;   // syndrome number - 1

    reg [3:0] iter, iter_nxt;                  // outer loop counter
    reg [2:0] degree_r, degree_r_nxt;
    reg [9:0] prev_discrepancy, prev_discrepancy_nxt; // b
    reg [9:0] inv_discrepancy, inv_discrepancy_nxt;
    reg [9:0] curr_discrepancy, curr_discrepancy_nxt;
    reg [9:0] coef, coef_nxt;

    reg [3:0] disc_iter, disc_iter_nxt;
    reg [3:0] distance, distance_nxt; // distance since last major update

    assign mul_out_a = (state == BM_DISC) ? sigma[disc_iter] : 
                       (state == BM_COEF) ? curr_discrepancy : 
                       (state == BM_UPDATE) ? coef :10'd0;
    assign mul_out_b = (state == BM_DISC) ? rdata : // syndrome[iter - disc_iter]
                       (state == BM_COEF) ? inv_discrepancy : 
                       (state == BM_UPDATE) ? prev_sigma[disc_iter] :10'd0;
    assign lut_out   = (state == BM_INV)  ? prev_discrepancy : 10'd0;

    wire [3:0] sigma_len;
    assign sigma_len = (&code) ? 4'd5 : 4'd3;  // sigma[0..4]
    wire [3:0] pos;
    assign pos = disc_iter + distance;
    
    assign sigma1 = sigma[1];
    assign sigma2 = sigma[2];
    assign sigma3 = sigma[3];
    assign sigma4 = sigma[4];
    assign degree = degree_r;

    // only read from syndrome regFile
    assign re       = ((state == BM_INIT) | (state == BM_DISC)) ? 1'b1 : 1'b0;
    assign raddr    = (state == BM_INIT) ? iter :
                      (state == BM_DISC) ? (iter - disc_iter) : 3'd0;

    integer i;
	// FSM
	always @(*) begin
		state_nxt 	            = state;
        degree_r_nxt            = degree_r;
        iter_nxt                = iter;
        distance_nxt            = distance;
        disc_iter_nxt           = disc_iter;
        curr_discrepancy_nxt    = curr_discrepancy;
        inv_discrepancy_nxt     = inv_discrepancy;
        prev_discrepancy_nxt    = prev_discrepancy;
        coef_nxt                = coef;
        inv                     = 1'b0;
        mul                     = 1'b0;
        done                    = 1'b0;
        for (i = 0; i < 5; i = i + 1) begin
            sigma_nxt[i]        = sigma[i];
            prev_sigma_nxt[i]   = prev_sigma[i];
            temp_sigma_nxt[i]   = temp_sigma[i];
        end
		case (state)
			BM_IDLE: begin
                if (en) begin
                    sigma_nxt[0]        = 10'd1;
                    prev_sigma_nxt[0]   = 10'd1;
                    for (i = 1; i < 5; i = i + 1) begin
                        sigma_nxt[i]        = 10'd0;
                        prev_sigma_nxt[i]   = 10'd0;
                    end
                    iter_nxt            = 4'd0;
                    degree_r_nxt        = 3'd0;
                    distance_nxt        = 4'd1;
                    curr_discrepancy_nxt = 10'd0;
                    inv_discrepancy_nxt  = 10'd0;
                    prev_discrepancy_nxt = 10'd1;
                    coef_nxt             = 10'd0;
                    state_nxt            = BM_INIT;
                end
			end
			BM_INIT: begin
				state_nxt 	            = (degree_r == 3'd0) ? BM_CHECK : BM_DISC;
                disc_iter_nxt           = (degree_r == 3'd0) ? 4'd0 : 4'd1;
                curr_discrepancy_nxt    = rdata; // syndrome[iter]
			end
            BM_DISC: begin // disc_iter is now 1-based
                if (disc_iter == degree_r) begin
                    state_nxt       = BM_CHECK;
                    disc_iter_nxt   = 4'd0; // can be reused by BM_UPDATE
                end else begin 
                    state_nxt       = BM_DISC;
                    disc_iter_nxt   = disc_iter + 4'd1;
                end
                mul                 = 1'b1;
                curr_discrepancy_nxt = curr_discrepancy ^ mul_in;
            end
            BM_CHECK: begin
                if (curr_discrepancy == 10'd0) begin
                    state_nxt           = (iter == max_iter) ? BM_DONE : BM_INIT;
                    distance_nxt        = distance + 4'd1;
                    iter_nxt            = iter + 4'd1;
                end else begin
                    state_nxt = BM_INV;
                end
            end
            BM_INV: begin // 1 cycle, latch from LUT
                inv = 1'b1;
                inv_discrepancy_nxt = lut_in;
                state_nxt = BM_COEF;
            end
            BM_COEF: begin // 1 cycle, get coef
                mul = 1'b1;
                coef_nxt = mul_in;
                state_nxt = BM_UPDATE;
                for (i = 0; i < 5; i = i + 1) begin
                    temp_sigma_nxt[i] = sigma[i];
                end
            end
            BM_UPDATE: begin // now disc_iter is 0-based
                mul = 1'b1;
                if (pos < sigma_len) begin
                    sigma_nxt[pos] = sigma[pos] ^ mul_in;
                end
                state_nxt = BM_UPDATE;
                disc_iter_nxt = disc_iter + 4'd1;
                if (disc_iter == (sigma_len - 4'd1)) begin 
                    if ((degree_r << 1) <= iter) begin // major update
                        for (i = 0; i < 5; i = i + 1) begin
                            prev_sigma_nxt[i] = temp_sigma[i];
                        end
                        degree_r_nxt = iter + 4'd1 - degree_r;
                        prev_discrepancy_nxt = curr_discrepancy;
                        distance_nxt = 4'd1;
                    end
                    else begin
                        distance_nxt = distance + 4'd1;
                    end
                    iter_nxt = iter + 4'd1;
                    state_nxt = (iter == max_iter) ? BM_DONE : BM_INIT;
                end 
            end
            BM_DONE: begin
                done = 1'b1;
                state_nxt = BM_IDLE;
            end
            default: begin
                state_nxt            = BM_IDLE;
                iter_nxt             = 4'd0;
                disc_iter_nxt        = 4'd1;
                distance_nxt         = 4'd0;
                degree_r_nxt         = 3'd0;

                curr_discrepancy_nxt = 10'd0;
                inv_discrepancy_nxt  = 10'd0;
                prev_discrepancy_nxt = 10'd1;
                coef_nxt             = 10'd0;

                for (i = 0; i < 5; i = i + 1) begin
                    sigma_nxt[i]      = (i == 0) ? 10'd1 : 10'd0;
                    prev_sigma_nxt[i] = (i == 0) ? 10'd1 : 10'd0;
                    temp_sigma_nxt[i] = (i == 0) ? 10'd1 : 10'd0;
                end

                inv  = 1'b0;
                mul  = 1'b0;
                done = 1'b0;
            end
		endcase
	end

	// Sequential logic
	always @(posedge clk) begin
		if (!rstn) begin
			state 	    <= BM_IDLE;
            iter        <= 4'd0;
            degree_r    <= 3'd0;
            disc_iter   <= 4'd1;
            distance   <= 4'd0;
            curr_discrepancy <= 10'd0;
            inv_discrepancy <= 10'd0;
            prev_discrepancy <= 10'd0;
            coef <= 10'd0;
            sigma[0]        <= 10'd1;
            prev_sigma[0]   <= 10'd1;
            temp_sigma[0]   <= 10'd1;
            for (i = 1; i < 5; i = i + 1) begin
                sigma[i]        <= 10'd0;
                prev_sigma[i]   <= 10'd0;
                temp_sigma[i]   <= 10'd0;
            end
		end else begin
			state 	    <= state_nxt;
            iter        <= iter_nxt;
            degree_r    <= degree_r_nxt;
            disc_iter   <= disc_iter_nxt;
            distance   <= distance_nxt;
            curr_discrepancy <= curr_discrepancy_nxt;
            inv_discrepancy <= inv_discrepancy_nxt;
            prev_discrepancy <= prev_discrepancy_nxt;
            coef <= coef_nxt;
            for (i = 0; i < 5; i = i + 1) begin
                sigma[i]        <= sigma_nxt[i];
                prev_sigma[i]   <= prev_sigma_nxt[i];
                temp_sigma[i]   <= temp_sigma_nxt[i];
            end
		end
	end

`ifdef DEBUG
// Debug print of latched syndromes when they are stored
always @(posedge clk) begin
	if (!rstn) begin
		// no-op
	end else if (done) begin
        if (degree == 3'd0) begin
            $display("[BM] DONE: sigma = [1], L = %0d", degree);
        end else if (degree == 3'd1) begin
            $display("[BM] DONE: sigma = [1, %0d], L = %0d", sigma1, degree);
        end else if (degree == 3'd2) begin
            $display("[BM] DONE: sigma = [1, %0d, %0d], L = %0d", sigma1, sigma2, degree);
        end else if (degree == 3'd3) begin
            $display("[BM] DONE: sigma = [1, %0d, %0d, %0d], L = %0d", sigma1, sigma2, sigma3, degree);
        end else if (degree == 3'd4) begin
            $display("[BM] DONE: sigma = [1, %0d, %0d, %0d, %0d], L = %0d", sigma1, sigma2, sigma3, sigma4, degree);
        end else begin
            $display("[BM] DONE: sigma = [1, %0d, %0d, %0d, %0d], L = %0d (invalid)", sigma1, sigma2, sigma3, sigma4, degree);
        end
    end
end
`endif

`ifdef DEBUG
// Debug logging for BM intermediate steps (simplified to match py_BCH.py format)
always @(posedge clk) begin
    if (en && rstn) begin
        case (state)
            BM_INIT: begin
                $display("[BM] iter=%0d L=%0d m_iter=%0d b=%0d S[n]=%0d", 
                    iter, degree_r, distance, prev_discrepancy, rdata);
                if (degree_r > 0) begin
                    $display("[BM]   C[0..L] = [1,%0d,%0d,%0d,%0d]", 
                        sigma[1], sigma[2], sigma[3], sigma[4]);
                    $display("[BM]   B[0..L] = [1,%0d,%0d,%0d,%0d]", 
                        prev_sigma[1], prev_sigma[2], prev_sigma[3], prev_sigma[4]);
                end
            end
            BM_CHECK: begin
                $display("[BM]   discrepancy d = %0d", curr_discrepancy);
                if (curr_discrepancy != 10'd0) begin
                    $display("[BM]   non-zero d");
                end
            end
            BM_COEF: begin
                $display("[BM]   coef = %0d", coef_nxt);
            end
            BM_UPDATE: begin
                // $display("[BM] BM_UPDATE: disc_iter = %0d", disc_iter);
                if (disc_iter == sigma_len) begin
                    if ((degree_r << 1) <= iter) begin
                        $display("[BM]   length increased: new L=%0d, new b=%0d, reset m_iter=1", 
                            degree_r_nxt, prev_discrepancy_nxt);
                    end else begin
                        $display("[BM]   length unchanged, m_iter -> %0d", distance_nxt);
                    end
                end
            end
        endcase
    end
end
`endif

endmodule