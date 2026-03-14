module regFile_4P # ( // designed for 4 parallel read / write ports
    parameter DEPTH = 8,
    parameter ADDR_W = 3,
    parameter DATA_W = 10
) (
    input clk,
    input rstn,
    input clr,
    // write port
    input [3:0] we,              // allow control of how many ports to use
    input [4*ADDR_W-1: 0] waddr, // {waddr_3, waddr_2, waddr_1, waddr_0}
    input [4*DATA_W-1: 0] wdata, // {wdata_3, wdata_2, wdata_1, wdata_0}
    // read port
    input re,
    input [4*ADDR_W-1: 0] raddr, // {raddr_3, raddr_2, raddr_1, raddr_0}
    output [4*DATA_W-1: 0] rdata // {rdata_3, rdata_2, rdata_1, rdata_0}
);

    reg  [DATA_W-1: 0] mem [0:DEPTH-1];
    wire [ADDR_W-1:0] waddr0, waddr1, waddr2, waddr3;
    wire [DATA_W-1:0] wdata0, wdata1, wdata2, wdata3;
    wire [ADDR_W-1:0] raddr0, raddr1, raddr2, raddr3;

    // unpack input signals
    assign waddr3 = waddr[4*ADDR_W-1 -: ADDR_W];
    assign waddr2 = waddr[3*ADDR_W-1 -: ADDR_W];
    assign waddr1 = waddr[2*ADDR_W-1 -: ADDR_W];
    assign waddr0 = waddr[ADDR_W-1   -: ADDR_W];

    assign wdata3 = wdata[4*DATA_W-1 -: DATA_W];
    assign wdata2 = wdata[3*DATA_W-1 -: DATA_W];
    assign wdata1 = wdata[2*DATA_W-1 -: DATA_W];
    assign wdata0 = wdata[DATA_W-1   -: DATA_W];

    assign raddr3 = raddr[4*ADDR_W-1 -: ADDR_W];
    assign raddr2 = raddr[3*ADDR_W-1 -: ADDR_W];
    assign raddr1 = raddr[2*ADDR_W-1 -: ADDR_W];
    assign raddr0 = raddr[ADDR_W-1   -: ADDR_W];

    integer i;
    // synchronous clear / write
    always @ (posedge clk) begin
        if (!rstn) begin
            for (i = 0; i < DEPTH; i = i + 1) mem[i] <= {DATA_W{1'b0}};
        end else if (clr) begin
            for (i = 0; i < DEPTH; i = i + 1) mem[i] <= {DATA_W{1'b0}};
        end else begin
            if (we[0]) mem[waddr0] <= wdata0;
            if (we[1]) mem[waddr1] <= wdata1;
            if (we[2]) mem[waddr2] <= wdata2;
            if (we[3]) mem[waddr3] <= wdata3;
        end
    end

    // combinational read
    assign rdata = (re) ? {mem[raddr3], mem[raddr2], mem[raddr1], mem[raddr0]} : {4*DATA_W{1'b0}};

endmodule