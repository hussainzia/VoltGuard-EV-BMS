// -----------------------------------------------------------------------------
// tb_safety_monitor - self-checking, vector-driven testbench.
// Replays a command file produced by rtl/model/golden.py and compares every
// APB read against the golden model. Usage (Icarus):
//   vvp tb.vvp +VEC=rtl/tb/vectors/isc_hard_short.memh
// -----------------------------------------------------------------------------
`timescale 1ns/1ps
`default_nettype none
module tb_safety_monitor;
    localparam MAXN = 600000;
    reg  [47:0] mem [0:MAXN-1];
    reg  clk = 1'b0, rst_n = 1'b0;
    always #5 clk = ~clk;

    reg         psel = 0, penable = 0, pwrite = 0;
    reg  [7:0]  paddr = 0;
    reg  [31:0] pwdata = 0;
    wire [31:0] prdata;
    wire        pready, pslverr;
    reg         scan_start = 0, byte_valid = 0, i_valid = 0;
    reg  [7:0]  byte_data = 0;
    reg  [15:0] i_sample = 0;
    wire        fault_n, irq;

    vg_safety_monitor #(.NCELLS(96), .WDT_PRESC(10)) dut (
        .clk(clk), .rst_n(rst_n), .psel(psel), .penable(penable), .pwrite(pwrite), .paddr(paddr),
        .pwdata(pwdata), .prdata(prdata), .pready(pready), .pslverr(pslverr),
        .scan_start(scan_start), .byte_valid(byte_valid), .byte_data(byte_data),
        .i_valid(i_valid), .i_sample(i_sample), .fault_n(fault_n), .irq(irq)
    );

    integer pc = 0, errors = 0, checks = 0, cycles = 0, k;
    reg [7:0]  op;
    reg [7:0]  addr;
    reg [31:0] data;
    reg [1023:0] vec;
    always @(posedge clk) cycles = cycles + 1;

    task idle(input integer n); begin repeat (n) @(posedge clk); end endtask

    initial begin
        if (!$value$plusargs("VEC=%s", vec)) begin
            $display("usage: +VEC=<file.memh>");
            $finish;
        end
        for (k = 0; k < MAXN; k = k + 1) mem[k] = 48'hFF0000000000;
        $readmemh(vec, mem);
        idle(4);
        rst_n = 1'b1;
        idle(2);
        forever begin
            {op, addr, data} = mem[pc];
            pc = pc + 1;
            case (op)
                8'h00: begin byte_data <= data[7:0]; byte_valid <= 1'b1; idle(1); byte_valid <= 1'b0; idle(3); end
                8'h01: begin scan_start <= 1'b1; idle(1); scan_start <= 1'b0; idle(1); end
                8'h02: begin i_sample <= data[15:0]; i_valid <= 1'b1; idle(1); i_valid <= 1'b0; idle(1); end
                8'h03: begin
                    psel <= 1; pwrite <= 1; paddr <= addr; pwdata <= data; penable <= 0; idle(1);
                    penable <= 1; idle(1);
                    psel <= 0; penable <= 0; pwrite <= 0; idle(1);
                end
                8'h04: begin
                    psel <= 1; pwrite <= 0; paddr <= addr; penable <= 0; idle(1);
                    penable <= 1; #1;
                    checks = checks + 1;
                    if (prdata !== data) begin
                        errors = errors + 1;
                        if (errors <= 20)
                            $display("MISMATCH line %0d addr 0x%02h: got 0x%08h expected 0x%08h", pc, addr, prdata, data);
                    end
                    idle(1);
                    psel <= 0; penable <= 0; idle(1);
                end
                8'h05: idle(data);
                default: begin
                    $display("%s: %0d commands, %0d checks, %0d errors, %0d cycles, fault_n=%b",
                             (errors == 0) ? "PASS" : "FAIL", pc - 1, checks, errors, cycles, fault_n);
                    $finish;
                end
            endcase
        end
    end
endmodule
`default_nettype wire
