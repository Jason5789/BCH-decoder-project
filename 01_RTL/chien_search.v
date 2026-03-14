module chien_search(  //Find roots of error locator polynomial
	input clk,
	input rstn,
	input en,
    input   [9:0] bit_num,
    // gf_mul ports (parallel)
	input   [39:0] mul_in,
    output  [39:0] mul_out_a,
	output  [39:0] mul_out_b,
    // LUT ports (parallel)
	input   [39:0] lut_in,
	output  [39:0] lut_out,
    // sigma coefficients
	input   [9:0] sigma1,             // sigma[1] coefficient
	input   [9:0] sigma2,             // sigma[2] coefficient
	input   [9:0] sigma3,             // sigma[3] coefficient
	input   [9:0] sigma4,             // sigma[4] coefficient
	input   [2:0] degree,             // degree of error locator polynomial (1-4)
    // regFile ports
    output reg we,
    output reg [9:0] wdata,
    output reg [2:0] waddr,
    // control
	output [2:0] num_errors,    // number of errors found (0-4)
	output reg done,
    output reg alpha_lut,
    output reg mul
);

	localparam CHIEN_IDLE   = 2'd0;
	localparam CHIEN_MUL    = 2'd1;
    localparam CHIEN_CHECK  = 2'd2;
	localparam CHIEN_DONE   = 2'd3;

	reg [1:0] state, state_nxt;

    reg [9:0] counter, counter_nxt; // count through 0 to (bit_num - 1), position index
    reg [9:0] alpha_pr     [3:0];      // fetched alpha values from LUT
    reg [9:0] alpha_pr_nxt [3:0];

    reg [9:0] sigma         [0:3];
    reg [9:0] sigma_nxt     [0:3];

    reg [2:0] degree_r, degree_r_nxt;

    wire [3:0] m_bits;
    assign m_bits = (bit_num == 10'd63) ? 4'd6 : (bit_num == 10'd255) ? 4'd8 : 4'd10;

    wire [9:0] counter_exp;
    assign counter_exp = (counter == 10'd0) ? 10'd0 : (bit_num - counter); // map to 0 to bit_num - 1 first

    wire [12:0] lut_raw [3:0];
    wire [9:0]  lut     [3:0];

    assign lut_raw[0] = (alpha_lut) ? counter_exp * 3'd1 : 13'd0; // x^1
    assign lut_raw[1] = (alpha_lut) ? counter_exp * 3'd2 : 13'd0; // x^2
    assign lut_raw[2] = (alpha_lut) ? counter_exp * 3'd3 : 13'd0; // x^3
    assign lut_raw[3] = (alpha_lut) ? counter_exp * 3'd4 : 13'd0; // x^4

    genvar j;
    generate 
        for (j = 0; j < 4; j = j + 1) begin : gf_modulo_bank
            gf_modulo gf_modulo (
                .raw_value({1'b0, lut_raw[j]}),
                .modulus(bit_num),
                .m_bits(m_bits),
                .result(lut[j])
            );
        end
    endgenerate

    assign lut_out      = (alpha_lut) ? ({lut[3], lut[2], lut[1], lut[0]}) : 10'd0;

    // paraellel multiplication
    wire [9:0] mul_a [3:0];
    assign mul_a[0]     = (mul) ? alpha_pr[0] : 10'd0;
    assign mul_a[1]     = (mul) ? alpha_pr[1] : 10'd0;
    assign mul_a[2]     = (mul) ? alpha_pr[2] : 10'd0;
    assign mul_a[3]     = (mul) ? alpha_pr[3] : 10'd0;
    wire [9:0] mul_b [3:0];
    assign mul_b[0]     = (mul) ? sigma[0] : 10'd0;
    assign mul_b[1]     = (mul) ? sigma[1] : 10'd0;
    assign mul_b[2]     = (mul) ? sigma[2] : 10'd0;
    assign mul_b[3]     = (mul) ? sigma[3] : 10'd0;

    assign mul_out_a    = (mul) ? {mul_a[3], mul_a[2], mul_a[1], mul_a[0]} : 10'd0;
    assign mul_out_b    = (mul) ? {mul_b[3], mul_b[2], mul_b[1], mul_b[0]} : 10'd0;

    reg [2:0] error_idx, error_idx_nxt; // tracks how many errors so far
    assign num_errors = error_idx;

    reg [39:0] mul_in_pr, mul_in_pr_nxt; // pipeline reg

    reg [9:0] sum;

    wire [9:0] t1 = mul_in_pr[9:0]    ^ 10'd1;
    wire [9:0] t2 = mul_in_pr[19:10]  ^ t1;
    wire [9:0] t3 = mul_in_pr[29:20]  ^ t2;
    wire [9:0] t4 = mul_in_pr[39:30]  ^ t3;

    integer i;
	// FSM
	always @(*) begin
		state_nxt        = state;
		done             = 1'b0;
        counter_nxt      = counter;
        degree_r_nxt     = degree_r;
        error_idx_nxt    = error_idx;
        for (i = 0; i < 4; i = i + 1) begin
            alpha_pr_nxt[i] = alpha_pr[i];
        end
        mul_in_pr_nxt    = mul_in_pr;
        sum              = 10'd0;
        // control signals
        alpha_lut        = 1'b0;
        mul              = 1'b0;
        we               = 1'b0;
        waddr            = 3'd0;
        wdata            = 10'd0;
		case (state)
			CHIEN_IDLE: begin
				if (en) begin
					state_nxt       = (degree == 3'd0) ? CHIEN_DONE : CHIEN_MUL;
                    degree_r_nxt    = degree;
                    // warm-up
                    alpha_lut       = 1'b1;
                    alpha_pr_nxt[3] = lut_in[39:30];
                    alpha_pr_nxt[2] = lut_in[29:20];
                    alpha_pr_nxt[1] = lut_in[19:10];
                    alpha_pr_nxt[0] = lut_in[9:0];
				end
			end
            CHIEN_MUL: begin   // fetch multiplication only
                mul                 = 1'b1;
                mul_in_pr_nxt       = mul_in;
                counter_nxt         = counter + 10'd1;
                state_nxt           = CHIEN_CHECK;
            end
            CHIEN_CHECK: begin // xor and write, meanwhile, fetch from LUT for alpha
                alpha_lut           = 1'b1;
                alpha_pr_nxt[3]     = lut_in[39:30];
                alpha_pr_nxt[2]     = lut_in[29:20];
                alpha_pr_nxt[1]     = lut_in[19:10];
                alpha_pr_nxt[0]     = lut_in[9:0];
                // degree tells us how many adds to do
                case (degree_r)
                    3'd1: sum       = t1; // degree == 1
                    3'd2: sum       = t2; // degree == 2
                    3'd3: sum       = t3; // degree == 3
                    3'd4: sum       = t4; // degree == 4
                    default: sum    = 10'd0;
                endcase
                if (sum == 10'd0) begin
                    error_idx_nxt   = error_idx + 3'd1;
                    we              = 1'b1;
                    waddr           = error_idx;
                    wdata           = counter - 10'd1; // IMPORTANT: since counter is incremented before this state, we need to subtract 1
                end
                if ((counter == bit_num) | (error_idx_nxt == degree_r)) begin
                    state_nxt       = CHIEN_DONE;
                end else begin
                    state_nxt       = CHIEN_MUL;
                end
            end
			CHIEN_DONE: begin // has the error_idx here! (so it's safe to use when done is high)
				done                = 1'b1;
				state_nxt           = CHIEN_IDLE;
                counter_nxt         = 10'd0;
                error_idx_nxt       = 3'd0;
                for (i = 0; i < 4; i = i + 1) begin
                    alpha_pr_nxt[i] = 10'd0;
                end
			end
            default: begin
                state_nxt           = CHIEN_IDLE;
                counter_nxt         = 10'd0;
                degree_r_nxt        = 3'd0;
                error_idx_nxt       = 3'd0;
                mul_in_pr_nxt       = 40'd0;
                for (i = 0; i < 4; i = i + 1) begin
                    alpha_pr_nxt[i] = 10'd0;
                end
                done                = 1'b0;
                sum                 = 10'd0;
                alpha_lut           = 1'b0;
                mul                 = 1'b0;
                we                  = 1'b0;
                waddr               = 3'd0;
                wdata               = 10'd0;
            end
		endcase
	end

    always @(*) begin
        for (i = 0; i < 4; i = i + 1) begin
            sigma_nxt[i] = sigma[i];
        end
        if (en & (state == CHIEN_IDLE)) begin
            sigma_nxt[0] = sigma1;
            sigma_nxt[1] = sigma2;
            sigma_nxt[2] = sigma3;
            sigma_nxt[3] = sigma4;
        end
    end

	// Sequential logic
	always @(posedge clk) begin
		if (!rstn) begin
			state 			<= CHIEN_IDLE;
            counter         <= 10'd0;
            degree_r        <= 3'd0;
            error_idx       <= 3'd0;
            mul_in_pr       <= 40'd0;
			for (i = 0; i < 4; i = i + 1) begin
				sigma[i] <= 10'd0;
                alpha_pr[i] <= 10'd0;
			end
        end else begin
			state 			<= state_nxt;
            counter         <= counter_nxt;
            degree_r        <= degree_r_nxt;
            error_idx       <= error_idx_nxt;
            mul_in_pr       <= mul_in_pr_nxt;
			for (i = 0; i < 4; i = i + 1) begin
				sigma[i] <= sigma_nxt[i];
                alpha_pr[i] <= alpha_pr_nxt[i];
			end
		end
	end

endmodule