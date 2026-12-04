// -----------------------------------------------------------------------------
// vg_watchdog - windowed watchdog for the BMS microcontroller.
// The MCU must kick (write 0xA5 to the KICK register) after at least
// `win_min` and before `timeout` ticks; ticks are clk / 2^PRESC.
// Too early or too late -> sticky `expired`: a crashed or runaway MCU
// cannot keep the contactors closed.
// -----------------------------------------------------------------------------
`default_nettype none
module vg_watchdog #(
    parameter PRESC = 10
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,
    input  wire        enable,
    input  wire        kick,
    input  wire [15:0] win_min,
    input  wire [15:0] timeout,
    output reg         expired,
    output reg         early_kick
);
    reg [PRESC-1:0] pre;
    reg [15:0]      ticks;
    always @(posedge clk) begin
        if (!rst_n || clear) begin
            pre <= {PRESC{1'b0}}; ticks <= 16'd0; expired <= 1'b0; early_kick <= 1'b0;
        end else if (enable) begin
            pre <= pre + 1'b1;
            if (kick) begin
                if (ticks < win_min) begin
                    expired <= 1'b1;
                    early_kick <= 1'b1;
                end
                ticks <= 16'd0;
                pre <= {PRESC{1'b0}};
            end else if (&pre) begin
                if (ticks != 16'hFFFF) ticks <= ticks + 16'd1;
                if (ticks + 16'd1 > timeout) expired <= 1'b1;
            end
        end
    end
endmodule
`default_nettype wire
