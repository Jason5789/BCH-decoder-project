module regFile # (
    parameter DEPTH = 8,
    parameter ADDR_W = 3,
    parameter DATA_W = 10
) (
    input clk,
    input rstn,
    input clr,
    // write port
    input we,
    input [ADDR_W-1: 0] waddr,
    input [DATA_W-1: 0] wdata,
    // read port
    input re,
    input [ADDR_W-1: 0] raddr,
    output [DATA_W-1: 0] rdata
);

    reg [DATA_W-1: 0] mem [0:DEPTH-1];

    integer i;
    // synchronous clear / write
    always @ (posedge clk) begin
        if (!rstn) begin
            for (i = 0; i < DEPTH; i = i + 1) mem[i] <= {DATA_W{1'b0}};
        end else if (clr) begin
            for (i = 0; i < DEPTH; i = i + 1) mem[i] <= {DATA_W{1'b0}};
        end else if (we) begin
            mem[waddr] <= wdata;
        end
    end

    // combinational read
    assign rdata = (re) ? mem[raddr] : {DATA_W{1'b0}};

endmodule

module regFile_NCLR # (
    parameter DEPTH = 8,
    parameter ADDR_W = 3,
    parameter DATA_W = 10
) (
    input clk,
    input rstn,
    // write port
    input we,
    input [ADDR_W-1: 0] waddr,
    input [DATA_W-1: 0] wdata,
    // read port
    input re,
    input [ADDR_W-1: 0] raddr,
    output [DATA_W-1: 0] rdata
);

    reg [DATA_W-1: 0] mem [0:DEPTH-1];

    integer i;
    // synchronous clear / write
    always @ (posedge clk) begin
        if (!rstn) begin
            for (i = 0; i < DEPTH; i = i + 1) mem[i] <= {DATA_W{1'b0}};
        end else if (we) begin
            mem[waddr] <= wdata;
        end
    end

    // combinational read
    assign rdata = (re) ? mem[raddr] : {DATA_W{1'b0}};

endmodule