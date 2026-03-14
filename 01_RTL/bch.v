module bch(
	input clk,
	input rstn,
	input mode,
	input [1:0] code,
	input set,
	input [63:0] idata,
	output ready,
	output finish,
	output [9:0] odata
);
// ---------------------------------------------------------------------------
// Parameters
// ---------------------------------------------------------------------------

localparam S_IDLE 		= 4'd0;
localparam S_SYND 		= 4'd1;
localparam S_BERLEKAMP 	= 4'd2;
localparam S_CHIEN 		= 4'd3;
localparam S_ERROR_OUT 	= 4'd4;
localparam S_SYND_UPDATE= 4'd5; // SOFT DECISION: update syndrome
localparam S_CORR_UPDATE= 4'd6; // SOFT DECISION: update correlation
localparam S_STORE_BEST = 4'd7;
localparam S_SORT       = 4'd8;
localparam S_DONE 		= 4'd9;

localparam CORR_W       = 20;

integer i;

// ---------------------------------------------------------------------------
// Reg / Wire
// ---------------------------------------------------------------------------
reg [3 :0] state, state_nxt;
reg [9 :0] odata_r, odata_r_nxt;
reg finish_r, finish_r_nxt;
reg mode_r, mode_r_nxt;
reg [1:0] code_r, code_r_nxt;

// Control to syndrome_calc submodule
wire synd_en;
wire synd_done;
wire [79:0] synd_out;

// Control to berlekamp_massey submodule
wire bm_en;
wire bm_done;
wire [9:0] sigma1, sigma2, sigma3, sigma4;  // sigma[1], sigma[2], sigma[3], sigma[4] (sigma[0] is always 1)
wire [2:0] degree;            				// number of errors (0-4), degree of error locator polynomial

// Control to chien_search submodule
wire chien_en;
wire chien_done;
wire [9:0] error_pos1, error_pos2, error_pos3, error_pos4;  // error positions (max 4 errors for t=4)
reg  [2:0] num_errors_r, num_errors_r_nxt;                  // number of errors found (0-4)
wire [2:0] num_errors; // wire from chien_search submodule

wire [9:0] bit_num;
assign bit_num = (code_r == 2'd1) ? 10'd63 :
                 (code_r == 2'd2) ? 10'd255 :
                 (code_r == 2'd3) ? 10'd1023 : 10'd0;

wire [2:0] t;
assign t       = (code_r == 2'd3) ? 3'd4 : 3'd2;   

// Control to error output state
wire error_out_en;
reg [2:0] error_out_idx, error_out_idx_nxt;  // Index for outputting error positions, up to 6 errors

// Control to correlation update state
wire corr_update_en;
wire corr_update_done;

// Control to syndrome update state
wire synd_update_en, synd_update_done;
reg no_skip, no_skip_nxt; // determine if decode failed. fail: skip, success: don't skip

// Control to store best state
wire store_best_en;
wire store_best_done;

// Control to sort best state
wire sort_en;
wire sort_done;

// Control to done state
wire done_en;
// ---------------------------------------------------------------------------
// Assignments
// ---------------------------------------------------------------------------
assign synd_en          = (state == S_SYND);
assign bm_en            = (state == S_BERLEKAMP);
assign chien_en         = (state == S_CHIEN);
assign error_out_en     = (state == S_ERROR_OUT);
assign store_best_en    = (state == S_STORE_BEST);
assign sort_en          = (state == S_SORT);
assign done_en          = (state == S_DONE);
assign synd_update_en   = (state == S_SYND_UPDATE);
assign finish           = finish_r;
assign odata            = odata_r;

// ---------------------------------------------------------------------------
// GF Multiplier & LUT ports
// ---------------------------------------------------------------------------
reg  [9:0] a [3:0];
reg  [9:0] b [3:0]; 
wire [9:0] c [3:0];
reg  [2:0] func [3:0];
wire [9:0] a_addr, b_addr, sum_addr;
wire [9:0] BM_a, BM_b, BM_lut_out;
wire [39:0] SY_a, SY_b;
reg  [9:0] BM_lut_in;
reg  [9:0] BM_mul_in;
reg  [39:0] SY_mul_in;
reg  [39:0] CH_mul_in;
wire [39:0] CH_lut_out; // parallel look up for chien search 
reg  [39:0] CH_lut_in;
wire [39:0] CH_a, CH_b; // parallel multplication for chien search 
wire inv;               // inversion request from bm
wire alpha_lut;         // alpha look up request from chien search
wire ch_mul, bm_mul;    // multiplication request from chien search and bm
wire sy_mul;            // multiplication request from syndrome calc

// to balance the mux tree, use the second instance for bm's inversion look up
always @ (*) begin
    for (i = 0; i < 4; i = i + 1) begin
        a[i] = 10'd0;
        b[i] = 10'd0;
        func[i] = 3'b000;
    end
    BM_lut_in = 10'd0;
    CH_lut_in = 40'd0;
    BM_mul_in = 10'd0;
    SY_mul_in = 40'd0;
    CH_mul_in = 40'd0;
    if (synd_en) begin
        if (sy_mul) begin
            a[0] = SY_a[9:0];   b[0] = SY_b[9:0];   func[0] = 3'b001;
            a[1] = SY_a[19:10]; b[1] = SY_b[19:10]; func[1] = 3'b001;
            a[2] = SY_a[29:20]; b[2] = SY_b[29:20]; func[2] = 3'b001;
            a[3] = SY_a[39:30]; b[3] = SY_b[39:30]; func[3] = 3'b001;
            SY_mul_in = {c[3], c[2], c[1], c[0]};
        end
    end
    if (bm_en) begin
        if (bm_mul) begin 
            a[0]    = BM_a;
            b[0]    = BM_b;
            func[0] = 3'b001;
            BM_mul_in = c[0];
        end else if (inv) begin
            a[1]    = BM_lut_out;
            func[1] = 3'b010;
            BM_lut_in = c[1];
        end
    end
    if (chien_en) begin
        if (ch_mul) begin
            a[0] = CH_a[9:0];   b[0] = CH_b[9:0];   func[0] = 3'b001;
            a[1] = CH_a[19:10]; b[1] = CH_b[19:10]; func[1] = 3'b001;
            a[2] = CH_a[29:20]; b[2] = CH_b[29:20]; func[2] = 3'b001;
            a[3] = CH_a[39:30]; b[3] = CH_b[39:30]; func[3] = 3'b001;
            CH_mul_in = {c[3], c[2], c[1], c[0]};
        end else if (alpha_lut) begin
            a[0] = CH_lut_out[9:0];   func[0] = 3'b100;
            a[1] = CH_lut_out[19:10]; func[1] = 3'b100;
            a[2] = CH_lut_out[29:20]; func[2] = 3'b100;
            a[3] = CH_lut_out[39:30]; func[3] = 3'b100;
            CH_lut_in = {c[3], c[2], c[1], c[0]};
        end
    end
    
end

// ---------------------------------------------------------------------------
//                      REGFILES PORTS (DECLARATIONS)
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Syndrome regFile ports declarations
// ---------------------------------------------------------------------------
wire [39:0] rdata;

// write ports (only syndrome writes)
wire [3:0] we_synd;
wire [11:0] waddr_synd;
wire [39:0] wdata_synd;

// read ports (syndrome, bma reads)
wire re_synd, re_bm;
wire [11:0] raddr_synd;
wire [2:0]  raddr_bm; 

// muxing for regFile ports
wire [3 :0] we;
wire re, clr;
wire [11:0] waddr, raddr;
wire [39:0] wdata;

// ---------------------------------------------------------------------------
// LLR regFile ports declarations
// ---------------------------------------------------------------------------
wire we_llr, re_llr; // we_llr controlled by syndrome_calc, since it will only be written at the syndrome calc stage once
wire [9:0] waddr_llr, raddr_llr;
wire [7:0] wdata_llr, rdata_llr;

// ---------------------------------------------------------------------------
// Error position regFile ports declarations
// ---------------------------------------------------------------------------
wire clr_errpos;
wire we_err, re_err;
wire [1:0] waddr_err, raddr_err;
wire [9:0] wdata_err, rdata_err;

// ---------------------------------------------------------------------------
// Best error RegFile Ports
// ---------------------------------------------------------------------------
reg store_best; // signal FSM to march to store best state at the end of the Syndrome update state
wire we_best_err, re_best_err;
wire [2:0] waddr_best_err, raddr_best_err;
wire [9:0] wdata_best_err, rdata_best_err;


// ---------------------------------------------------------------------------
//                       MODULES PORTS (DECLARATIONS)
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Syndrome calc
// ---------------------------------------------------------------------------
wire all_synd_zero; // if this is high, bypass to error output state (no errors)

// ---------------------------------------------------------------------------
// Syndrome update
// ---------------------------------------------------------------------------
wire [2:0] waddr_synd_update, raddr_synd_update;
wire [9:0] wdata_synd_update;

// ---------------------------------------------------------------------------
// Correlation update
// ---------------------------------------------------------------------------
wire [1:0] raddr_err_corr;
wire [9:0] raddr_llr_corr;
wire [7:0] fetched_llr;

// ---------------------------------------------------------------------------
// Store best
// ---------------------------------------------------------------------------
wire [2:0] raddr_store_best;
wire [9:0] wdata_store_best;
wire [2:0] waddr_store_best;
wire we_store_best;

// ---------------------------------------------------------------------------
// Chien search
// ---------------------------------------------------------------------------
wire we_chien;
wire [9:0] wdata_chien; 
wire [2:0] waddr_chien;

// ---------------------------------------------------------------------------
// Sort
// ---------------------------------------------------------------------------
wire [2:0] raddr_sort;
wire [9:0] wdata_sort;
wire [2:0] waddr_sort;
wire we_sort, re_sort;
wire done_sort;

// ---------------------------------------------------------------------------
//                                  ASSIGNMENTS
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Syndrome regFile ports assignments
// ---------------------------------------------------------------------------
// write ports muxing
assign we       = (synd_en) ? we_synd : (synd_update_en) ? 4'b0001 : 4'd0;
assign waddr    = (synd_en) ? waddr_synd : 
                  (synd_update_en) ? {9'd0, waddr_synd_update} :  // uses one port only
                  12'd0;
assign wdata    = (synd_en) ? wdata_synd : 
                  (synd_update_en) ? {30'd0, wdata_synd_update} : // uses one port only
                  40'd0;
// read ports muxing
assign re       = (synd_en) ? re_synd : (bm_en) ? re_bm : (synd_update_en) ? 1'b1 : 1'b0;
assign raddr    = (synd_en) ? raddr_synd : 
                  (bm_en) ? {9'd0, raddr_bm} :                   // uses one port only
                  (synd_update_en) ? {9'd0, raddr_synd_update} : // uses one port only
                  12'd0;
// clear port muxing
assign clr      = (done_en) ? 1'b1 : 1'b0;

// ---------------------------------------------------------------------------
// LLR regFile ports assignments
// ---------------------------------------------------------------------------
// LLR read (only used by corr_update)
assign re_llr       = (corr_update_en) ? 1'b1 : 1'b0;
assign raddr_llr    = (corr_update_en) ? raddr_llr_corr : 10'd0;

// ---------------------------------------------------------------------------
// Error position regFile ports assignments
// ---------------------------------------------------------------------------
// naming convention: [signal]_[regFile name], ex: we_err --> write enable for error position regFile
assign we_err       = (chien_en) ? we_chien : 1'b0;
assign re_err       = (error_out_en) ? 1'b1 : (corr_update_en) ? 1'b1 : (store_best_en) ? 1'b1 : 1'b0;
assign waddr_err    = (chien_en) ? waddr_chien : 2'd0;
assign wdata_err    = (chien_en) ? wdata_chien : 10'd0;
assign raddr_err    = (corr_update_en) ? raddr_err_corr : (store_best_en) ? raddr_store_best : (error_out_en) ? error_out_idx : 2'd0;
assign clr_errpos   = (bm_done) ? 1'b1 : 1'b0;

// ---------------------------------------------------------------------------
// Best error RegFile ports muxing
// ---------------------------------------------------------------------------
assign re_best_err = (error_out_en) ? 1'b1 : (sort_en) ? re_sort : 1'b0; // read at error output state
assign we_best_err = (store_best_en) ? we_store_best : (sort_en) ? we_sort : 1'b0;
assign waddr_best_err = (store_best_en) ? waddr_store_best : (sort_en) ? waddr_sort : 3'd0; // takes the output of store_best module
assign wdata_best_err = (store_best_en) ? wdata_store_best : (sort_en) ? wdata_sort : 10'd0; // takes the output of store_best module
assign raddr_best_err = (error_out_en) ? error_out_idx : (sort_en) ? raddr_sort : 2'd0;

// ---------------------------------------------------------------------------
// Common registers / wires
// ---------------------------------------------------------------------------
// SOFT-DECISION
reg [9:0] loc       [0:1]; // location of most and second most unreliable bits, obtained from syndrome calc, used to update syndrome
reg [9:0] loc_nxt   [0:1];
wire [9:0] loc0, loc1;     // register from syndrome_calc module
reg [1:0] test_cnt, test_cnt_nxt; // process 4 test patterns generated from base syndrome

// BOTH DECISION MODES
// when state == S_ERROR_OUT, top module reads from regFile for error positions
wire [9:0] curr_error;
assign curr_error   = (mode) ? rdata_best_err : rdata_err;

// ---------------------------------------------------------------------------
// SOFT-DECISION: Correlation update
// ---------------------------------------------------------------------------
reg signed [CORR_W-1: 0] best_corr, best_corr_nxt;
reg signed [CORR_W-1: 0] curr_corr, curr_corr_nxt;
reg signed [CORR_W-1: 0] base_corr, base_corr_nxt; // TODO: this is always positive
wire [8:0] wdata_corr;
wire we_corr;
wire add_back; // REPORT: for recovery 

// the maximum value of fetched_llr can be as high as 128
assign corr_update_en = (state == S_CORR_UPDATE);

always @ (*) begin
    best_corr_nxt   = best_corr;
    curr_corr_nxt   = curr_corr;
    base_corr_nxt   = base_corr;
    // control signals (wires)
    store_best      = 1'b0;
    if (we_corr) begin // base correlation in syndrome_calc
        base_corr_nxt = base_corr + wdata_corr;
    end else if (bm_done) begin // when syndrome is done, base corr is fully calculated, we register it when bm is done
        curr_corr_nxt = base_corr;
    end else if (corr_update_en) begin
        curr_corr_nxt = (add_back) ? (curr_corr + $signed({1'b0, fetched_llr, 1'b0})) : (curr_corr - $signed({1'b0, fetched_llr, 1'b0}));
    end else if (synd_update_done & no_skip) begin // tricky: when syndrome update is done, it can mean decode failed as well, so shouldn't update best_corr if decode fail
        curr_corr_nxt = base_corr;
        if (curr_corr > best_corr) begin 
            store_best      = 1'b1;
            best_corr_nxt   = curr_corr; // indicates we should store this set of positions
        end
    end
end

always @(posedge clk) begin
    if (!rstn) begin
        best_corr <= 0;
        curr_corr <= 0;
        base_corr <= 0;
    end else if (done_en) begin
        best_corr <= 0;
        curr_corr <= 0;
        base_corr <= 0;
    end else begin
        best_corr <= best_corr_nxt;
        curr_corr <= curr_corr_nxt;
        base_corr <= base_corr_nxt;
    end
end

// ---------------------------------------------------------------------------
// SOFT-DECISION: Error position final storage (register the best error positions)
// ---------------------------------------------------------------------------
wire [2:0] num_best_error;

// needs to register the best error number from store_best module as it resets when done is high
reg [2:0] num_best_error_r, num_best_error_r_nxt;
always @ (*) begin
    num_best_error_r_nxt        = num_best_error_r;
    if (store_best_done) begin
        num_best_error_r_nxt    = num_best_error; // register the value
    end
end

always @(posedge clk) begin
    if (!rstn) begin
        num_best_error_r        <= 3'd0;
    end else if (done_en) begin
        num_best_error_r        <= 3'd0;
    end else begin
        num_best_error_r        <= num_best_error_r_nxt;
    end
end

// ---------------------------------------------------------------------------
//                           MODULE INSTANTIATIONS
// ---------------------------------------------------------------------------
// ---------------------------------------------------------------------------
// Functional Modules
// ---------------------------------------------------------------------------
sort u_sort (
    .clk        (clk),
    .rstn       (rstn),
    .en         (sort_en),
    .num_best_error (num_best_error_r),
    .rdata      (rdata_best_err),
    .raddr      (raddr_sort),
    .wdata      (wdata_sort),
    .waddr      (waddr_sort),
    .we         (we_sort),
    .re         (re_sort),
    .done       (done_sort)
);

store_best u_store_best ( // this module will only be enabled if found a better correlation
    .clk        (clk),
    .rstn       (rstn),
    .en         (store_best_en),
    .num_errors (num_errors_r),
    .loc0       (loc[0]),
    .loc1       (loc[1]),
    .test_cnt   (test_cnt),
    // regFile ports (read from error position regFile)
    .rdata      (rdata_err), // rdata from error position regFile
    .raddr      (raddr_store_best),
    // regFile ports (write to final error position regFile)
    .we         (we_store_best), // controlled by store_best module since we don't write every cycle (only write when the positions are not cancelling one another)
    .wdata      (wdata_store_best),
    .waddr      (waddr_store_best),
    // control
    .num_best_error (num_best_error),
    .done       (store_best_done)
);

syndrome_update u_syndrome_update (
    .clk        (clk),
    .rstn       (rstn),
    .en         (synd_update_en),
    .code       (code_r),
    .loc0       (loc[0]),
    .loc1       (loc[1]),
    .test_cnt   (test_cnt),
    // regFile ports (syndrome regFile)
    .rdata      (rdata[9:0]), // only reads one port
    .raddr      (raddr_synd_update),
    .waddr      (waddr_synd_update),
    .wdata      (wdata_synd_update),
    // control
    .done       (synd_update_done)
);

syndrome_calc u_syndrome_calc (
    .clk        (clk),
    .rstn       (rstn),
    .en         (synd_en),
    .code       (code_r),
    .mode       (mode_r),
    .bit_num    (bit_num),
    .in         (idata),
    // gf_mul_ports
    .mul_in     (SY_mul_in),
    .mul_out_a  (SY_a),
    .mul_out_b  (SY_b),
    // regFile ports (syndrome regFile)
    .rdata      (rdata),
    .we         (we_synd),
    .re         (re_synd),
    .raddr      (raddr_synd),
    .waddr      (waddr_synd),
    .wdata      (wdata_synd),
    // regFile ports (LLR regFile)
    .we_llr     (we_llr),
    .waddr_llr  (waddr_llr),
    .wdata_llr  (wdata_llr),
    // update correlation
    .we_corr    (we_corr),
    .wdata_corr (wdata_corr),
    // output the two most unreliable bit locations
    .loc0       (loc0),
    .loc1       (loc1),
    // control
    .all_synd_zero (all_synd_zero),
    .ready      (ready),
    .done       (synd_done),
    .mul        (sy_mul)
);

berlekamp_massey u_berlekamp_massey (
	.clk        (clk),
	.rstn       (rstn),
	.en         (bm_en),
	.code       (code_r),
    // gf_mul
	.mul_in     (BM_mul_in),
    .mul_out_a  (BM_a),
    .mul_out_b  (BM_b),
    // LUT ports
    .lut_in     (BM_lut_in),
    .lut_out    (BM_lut_out), // --> LOG --> (bit_num - log_val) --> EXP
    // regFile ports
    .rdata      (rdata[9:0]), // only reads one port
    .re         (re_bm),
    .raddr      (raddr_bm),
    // sigma coefficients
	.sigma1     (sigma1),
	.sigma2     (sigma2), 
	.sigma3     (sigma3), 
	.sigma4     (sigma4), 
	.degree     (degree),
    // control
	.done       (bm_done),
    .inv        (inv),
    .mul        (bm_mul)
);

chien_search u_chien_search (
    .clk        (clk),
    .rstn       (rstn),
    .en         (chien_en),
    .bit_num    (bit_num),
    // gf_mul ports
    .mul_in     (CH_mul_in),
    .mul_out_a  (CH_a),
    .mul_out_b  (CH_b),
    // LUT ports
    .lut_in     (CH_lut_in),
    .lut_out    (CH_lut_out),
    // sigma coefficients
    .sigma1     (sigma1),
    .sigma2     (sigma2),
    .sigma3     (sigma3),
    .sigma4     (sigma4),
    .degree     (degree),
    // regFile ports
    .we         (we_chien),
    .waddr      (waddr_chien),
    .wdata      (wdata_chien),
    // control
    .num_errors (num_errors),
    .done       (chien_done),
    .alpha_lut  (alpha_lut),
    .mul        (ch_mul)
);

corr_update u_corr_update (
    .clk        (clk),
    .rstn       (rstn),
    .en         (corr_update_en),
    .test_cnt   (test_cnt),
    .loc0       (loc[0]),
    .loc1       (loc[1]),
    .num_errors (num_errors_r),
    .rdata_err  (rdata_err), // input
    .raddr_err  (raddr_err_corr), // output
    .rdata_llr  (rdata_llr), // input
    .raddr_llr  (raddr_llr_corr), // output
    .add_back   (add_back),
    .fetched_llr(fetched_llr),
    .done       (corr_update_done)
);

// ---------------------------------------------------------------------------
// RegFiles
// ---------------------------------------------------------------------------
regFile_4P # (
    .DEPTH(8),
    .ADDR_W(3),
    .DATA_W(10)
) regFile_U1 ( // syndrome
    .clk    (clk),
    .rstn   (rstn),
    .clr    (clr),
    .we     (we),
    .re     (re),
    .waddr  (waddr),  // {waddr_3, waddr_2, waddr_1, waddr_0}
    .wdata  (wdata),  // {wdata_3, wdata_2, wdata_1, wdata_0}
    .raddr  (raddr),  // {raddr_3, raddr_2, raddr_1, raddr_0}
    .rdata  (rdata)   // {rdata_3, rdata_2, rdata_1, rdata_0}
);

regFile_NCLR # (
    .DEPTH(1023), // MAX: 1023 8-bit signed LLR
    .ADDR_W(10),
    .DATA_W(8)
) regFile_U2 (
    .clk    (clk),
    .rstn   (rstn),
    .we     (we_llr),
    .re     (re_llr),
    .waddr  (waddr_llr),
    .wdata  (wdata_llr),
    .raddr  (raddr_llr),
    .rdata  (rdata_llr)
);

regFile # ( // error position regFile
    .DEPTH(4), // max 4 errors
    .ADDR_W(2),
    .DATA_W(10)
) regFile_U3 (
    .clk    (clk),
    .rstn   (rstn),
    .clr    (clr_errpos),
    .we     (we_err),
    .re     (re_err),
    .waddr  (waddr_err),
    .wdata  (wdata_err),
    .raddr  (raddr_err),
    .rdata  (rdata_err)
);

regFile # ( // error position final storage: stores the best error positions
    .DEPTH(6), // max 6 errors
    .ADDR_W(3),
    .DATA_W(10)
) regFile_U4 (
    .clk    (clk),
    .rstn   (rstn),
    .clr    (done_en), // when all is done, clear for next input pattern
    .we     (we_best_err),
    .re     (re_best_err),
    .waddr  (waddr_best_err),
    .wdata  (wdata_best_err),
    .raddr  (raddr_best_err),
    .rdata  (rdata_best_err)
);

// ---------------------------------------------------------------------------
// GF MULTIPLIER & LUTs (fixed at Hard decision), used by BM and Chien search
// ---------------------------------------------------------------------------
genvar j;
generate 
    for (j = 0; j < 4; j = j + 1) begin : gf_path_bank
        gf_path u_gf_path (
            .a(a[j]),
            .b(b[j]),
            .func(func[j]),
            .code(code_r),
            .bit_num(bit_num),
            .c(c[j])
        );
    end
endgenerate
// ---------------------------------------------------------------------------
// FSM
// ---------------------------------------------------------------------------

always @(*) begin
	state_nxt           = state;
	mode_r_nxt          = mode_r;
	code_r_nxt          = code_r;
	error_out_idx_nxt   = error_out_idx;
	odata_r_nxt         = odata_r;
	finish_r_nxt        = finish_r;
    num_errors_r_nxt    = num_errors_r;
    no_skip_nxt         = no_skip;      // needs to be remembered
    for (i = 0; i < 2; i = i + 1)
        loc_nxt[i]      = loc[i];
    // ------------------------------------------------------------------------
    // SOFT-DECISION
    // ------------------------------------------------------------------------
    test_cnt_nxt    = test_cnt;
	case (state) 
		S_IDLE: begin
			odata_r_nxt = 10'd0;
			if (set) begin
				mode_r_nxt 	= mode;
				code_r_nxt 	= code;
				state_nxt 	= S_SYND;
			end else begin
				state_nxt   = S_IDLE;
			end
		end
		S_SYND: begin
			if (synd_done) begin
                state_nxt       = S_BERLEKAMP;
                loc_nxt[0]      = loc0;
                loc_nxt[1]      = loc1;
            end else state_nxt  = S_SYND;
		end
		S_BERLEKAMP: begin
			if (bm_done) begin 
                if (mode) begin
                    state_nxt   = (degree <= t) ? S_CHIEN : S_SYND_UPDATE;
                    no_skip_nxt = (degree <= t);
                end else begin
                    state_nxt   = S_CHIEN;
                end
            end else begin
                if (all_synd_zero) begin // bypass to error out, both soft and hard will only reach here once
                    // error_out_idx_nxt = 2'd0;
                    state_nxt = S_ERROR_OUT;
                end else begin
                    state_nxt = S_BERLEKAMP;
                end
            end
		end
		S_CHIEN: begin
			if (chien_done) begin
                if (mode) begin     // SOFT-DECISION
                    state_nxt       = (|degree & (degree == num_errors)) ? S_CORR_UPDATE : S_SYND_UPDATE;
                    no_skip_nxt     = (|degree & (degree == num_errors));
                end else begin      // HARD-DECISION
                    state_nxt       = S_ERROR_OUT;
                end
                num_errors_r_nxt    = num_errors;       // register the num_errors from Chien search!
			end else begin
				state_nxt           = S_CHIEN;
                num_errors_r_nxt    = 3'd0;
			end
		end
        S_CORR_UPDATE: begin
            if (corr_update_done)   state_nxt = S_SYND_UPDATE;
            else                    state_nxt = S_CORR_UPDATE;
        end
        S_SYND_UPDATE: begin 
            if (synd_update_done) begin 
                if (no_skip & store_best) begin         // if decode success & best updated
                    state_nxt       = S_STORE_BEST;
                end else begin                          // if decode failed or best not updated
                    state_nxt       = (&test_cnt) ? S_SORT : S_BERLEKAMP;
                    test_cnt_nxt    = test_cnt + 2'd1;
                end
            end else state_nxt = S_SYND_UPDATE;
        end
        S_STORE_BEST: begin
            if (store_best_done) begin 
                state_nxt           = (&test_cnt) ? S_SORT : S_BERLEKAMP;
                test_cnt_nxt        = test_cnt + 2'd1;
            end else state_nxt      = S_STORE_BEST;
        end
        S_SORT: begin
            if (done_sort) state_nxt = S_ERROR_OUT;
            else           state_nxt = S_SORT;
        end
		S_ERROR_OUT: begin
            if (mode) begin
                if (num_best_error_r == 3'd0) begin
                    odata_r_nxt     = 10'd1023;
                    finish_r_nxt    = 1'b1;
                    state_nxt       = S_DONE;
                end else begin
                    odata_r_nxt     = curr_error;
                    error_out_idx_nxt = error_out_idx + 3'd1;
                    finish_r_nxt    = 1'b1;
                    state_nxt       = (error_out_idx == (num_best_error_r - 3'd1)) ? S_DONE : S_ERROR_OUT;
                end
            end else begin
                if (num_errors_r == 3'd0) begin
                    odata_r_nxt     = 10'd1023;
                    finish_r_nxt    = 1'b1;
                    state_nxt       = S_DONE;
                end else begin
                    odata_r_nxt     = curr_error;
                    error_out_idx_nxt = error_out_idx + 3'd1;
                    finish_r_nxt    = 1'b1;
                    state_nxt       = (error_out_idx == (num_errors_r - 3'd1)) ? S_DONE : S_ERROR_OUT;
                end
            end
		end
		S_DONE: begin
			finish_r_nxt            = 1'b0;
			odata_r_nxt             = 10'd0;
            error_out_idx_nxt       = 3'd0;
			state_nxt               = S_IDLE;
            num_errors_r_nxt        = 3'd0;
            test_cnt_nxt            = 2'd0;
		end
        default: begin
            state_nxt               = S_IDLE;
            mode_r_nxt              = 1'b0;
            code_r_nxt              = 2'd0;
            odata_r_nxt             = 10'd0;
            finish_r_nxt            = 1'b0;
            error_out_idx_nxt       = 3'd0;
            test_cnt_nxt            = 2'd0;
            num_errors_r_nxt        = 3'd0;
            no_skip_nxt             = 1'b0;
            for (i = 0; i < 2; i = i + 1)
                loc_nxt[i]          = 10'd0;
        end
	endcase
end

always @(posedge clk) begin
	if (!rstn) begin
		state 		    <= S_IDLE;
		finish_r 	    <= 0;
		mode_r 		    <= 0;
		code_r 		    <= 0;
		odata_r 	    <= 0;
		error_out_idx   <= 3'd0;
        test_cnt        <= 2'd0;
        num_errors_r    <= 3'd0;
        no_skip         <= 1'b0;
        for (i = 0; i < 2; i = i + 1)
            loc[i]      <= 10'd0;
	end else begin
		state 		    <= state_nxt;
		finish_r 	    <= finish_r_nxt;
		mode_r 		    <= mode_r_nxt;
		code_r 		    <= code_r_nxt;
		odata_r 	    <= odata_r_nxt;
		error_out_idx   <= error_out_idx_nxt;
        test_cnt        <= test_cnt_nxt;
        num_errors_r    <= num_errors_r_nxt;
        no_skip         <= no_skip_nxt;
        for (i = 0; i < 2; i = i + 1)
            loc[i]      <= loc_nxt[i];
	end
end

`ifdef DEBUG
// Debug logging for curr_corr updates
always @(posedge clk) begin
    if (!rstn) begin
        // no-op
    end else begin
        if (corr_update_en) begin
            $display("[curr_corr] time=%0t UPDATE (corr_update): curr_corr = %0d - (%0d << 1) = %0d", 
                $time, curr_corr, $signed({1'b0, fetched_llr}), curr_corr_nxt);
        end
    end
end
`endif

`ifdef DEBUG
// Debug logging for state duration (cycle counts)
reg [3:0] prev_state;
reg [31:0] state_cycle_count;

always @(posedge clk) begin
    if (!rstn) begin
        prev_state <= S_IDLE;
        state_cycle_count <= 0;
    end else begin
        if (state != prev_state) begin
            // State changed - log the previous state duration
            if (prev_state != S_IDLE || state_cycle_count > 0) begin
                case (prev_state)
                    S_IDLE: $display("[STATE_DURATION] time=%0t EXIT S_IDLE after %0d cycles", 
                        $time, state_cycle_count);
                    S_SYND: $display("[STATE_DURATION] time=%0t EXIT S_SYND after %0d cycles", 
                        $time, state_cycle_count);
                    S_BERLEKAMP: $display("[STATE_DURATION] time=%0t EXIT S_BERLEKAMP after %0d cycles", 
                        $time, state_cycle_count);
                    S_CHIEN: $display("[STATE_DURATION] time=%0t EXIT S_CHIEN after %0d cycles", 
                        $time, state_cycle_count);
                    S_SORT: $display("[STATE_DURATION] time=%0t EXIT S_SORT after %0d cycles", 
                        $time, state_cycle_count);
                    S_ERROR_OUT: $display("[STATE_DURATION] time=%0t EXIT S_ERROR_OUT after %0d cycles", 
                        $time, state_cycle_count);
                    S_SYND_UPDATE: $display("[STATE_DURATION] time=%0t EXIT S_SYND_UPDATE after %0d cycles", 
                        $time, state_cycle_count);
                    S_CORR_UPDATE: $display("[STATE_DURATION] time=%0t EXIT S_CORR_UPDATE after %0d cycles", 
                        $time, state_cycle_count);
                    S_STORE_BEST: $display("[STATE_DURATION] time=%0t EXIT S_STORE_BEST after %0d cycles", 
                        $time, state_cycle_count);
                    S_DONE: $display("[STATE_DURATION] time=%0t EXIT S_DONE after %0d cycles", 
                        $time, state_cycle_count);
                    default: $display("[STATE_DURATION] time=%0t EXIT UNKNOWN_STATE after %0d cycles", 
                        $time, state_cycle_count);
                endcase
            end
            // Enter new state
            case (state)
                S_IDLE: $display("[STATE_DURATION] time=%0t ENTER S_IDLE (num_best_errors=%0d, error_out_idx=%0d)", $time, num_best_error_r, error_out_idx);
                S_SYND: $display("[STATE_DURATION] time=%0t ENTER S_SYND", $time);
                S_BERLEKAMP: $display("[STATE_DURATION] time=%0t ENTER S_BERLEKAMP", $time);
                S_CHIEN: $display("[STATE_DURATION] time=%0t ENTER S_CHIEN", $time);
                S_SORT: $display("[STATE_DURATION] time=%0t ENTER S_SORT", $time);
                S_ERROR_OUT: $display("[STATE_DURATION] time=%0t ENTER S_ERROR_OUT", $time);
                S_SYND_UPDATE: $display("[STATE_DURATION] time=%0t ENTER S_SYND_UPDATE", $time);
                S_CORR_UPDATE: $display("[STATE_DURATION] time=%0t ENTER S_CORR_UPDATE", $time);
                S_STORE_BEST: $display("[STATE_DURATION] time=%0t ENTER S_STORE_BEST", $time);
                S_DONE: $display("[STATE_DURATION] time=%0t ENTER S_DONE (num_best_errors=%0d, error_out_idx=%0d)", $time, num_best_error_r, error_out_idx);
                default: $display("[STATE_DURATION] time=%0t ENTER UNKNOWN_STATE", $time);
            endcase
            prev_state <= state;
            state_cycle_count <= 1;
        end else begin
            // Same state - increment cycle count
            state_cycle_count <= state_cycle_count + 1;
        end
    end
end
`endif

endmodule