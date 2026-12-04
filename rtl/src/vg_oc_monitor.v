// -----------------------------------------------------------------------------
// vg_oc_monitor - fast hardware over-current trip and rest detection.
// Current samples are signed, 0.1 A/LSB, positive = discharge.
//  * trip when |I| > oc_th for oc_n consecutive samples (sticky)
//  * `scan_rest` reports whether every sample since the last scan_start was
//    within +-i_rest (used by the deviation monitor)
// -----------------------------------------------------------------------------
`default_nettype none
module vg_oc_monitor (
    input  wire               clk,
    input  wire               rst_n,
    input  wire               clear,
    input  wire               scan_start,
    input  wire               i_valid,
    input  wire signed [15:0] i_sample,
    input  wire [15:0]        oc_th,
    input  wire [7:0]         oc_n,
    input  wire [15:0]        i_rest,
    output reg                oc_flag,
    output reg                scan_rest
);
    wire [15:0] mag = i_sample[15] ? (~i_sample + 16'd1) : i_sample;
    reg  [7:0]  cnt;
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            cnt <= 8'd0; oc_flag <= 1'b0; scan_rest <= 1'b1;
        end else begin
            if (scan_start) scan_rest <= 1'b1;
            if (i_valid) begin
                if (mag > oc_th) begin
                    cnt <= (cnt == 8'hFF) ? cnt : cnt + 8'd1;
                    if (cnt + 8'd1 >= oc_n) oc_flag <= 1'b1;
                end else begin
                    cnt <= 8'd0;
                end
                if (mag > i_rest) scan_rest <= 1'b0;
            end
        end
    end
endmodule
`default_nettype wire
