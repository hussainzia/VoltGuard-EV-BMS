// -----------------------------------------------------------------------------
// vg_dev_cusum - hardware cell-deviation CUSUM (independent ISC safety net).
//
// Runs without the MCU. While the pack rests, a cell with an internal short
// sags relative to the others. For every valid scan:
//
//   dev_i  = code_i - mean_prev                 (mean of the previous scan)
//   phase IDLE : count consecutive rest scans; after relax_scans -> BASE
//   phase BASE : 8 scans, base_i = (sum of dev_i) >>> 3        -> MON
//   phase MON  : S_i = max(0, S_i + (base_i - dev_i) - k)
//                alarm (sticky) when S_i > h; first alarm cell recorded
//
// Any non-rest scan (current above i_rest) or active balancing returns to IDLE.
// The mean is sum * RECIP >> 24 with RECIP = round(2^24 / NCELLS), avoiding a
// divider. Arithmetic is bit-exact with rtl/model/golden.py.
//
// Coarse on purpose: the firmware's statistical detector finds soft shorts days
// earlier; this block catches hard shorts even if the MCU or its software fail.
// -----------------------------------------------------------------------------
`default_nettype none
module vg_dev_cusum #(
    parameter NCELLS = 96,
    parameter RECIP  = (16777216 + NCELLS / 2) / NCELLS
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,          // clears alarm and returns to IDLE
    input  wire        enable,
    input  wire        bal_active,
    input  wire        smp_valid,
    input  wire [7:0]  smp_cell,
    input  wire [15:0] smp_code,
    input  wire        scan_done,
    input  wire        scan_ok,
    input  wire        scan_rest,
    input  wire [15:0] k,              // drift allowance (LSB per scan)
    input  wire [23:0] h,              // alarm threshold
    input  wire [15:0] relax_scans,
    output reg         alarm,
    output reg  [7:0]  alarm_cell,
    output reg  [15:0] mean_prev,
    output reg  [1:0]  phase,
    output reg  [23:0] s_max           // largest S in the last MON scan (observability)
);
    localparam IW = $clog2(NCELLS);
    wire [IW-1:0] idx = smp_cell[IW-1:0];
    localparam IDLE = 2'd0, BASE = 2'd1, MON = 2'd2;

    reg  signed [19:0] bacc [0:NCELLS-1];  // BASE: running sum; MON: baseline
    reg         [23:0] s    [0:NCELLS-1];
    reg  [22:0] sum;
    reg  [15:0] rest_cnt;
    reg  [2:0]  base_cnt;
    reg         first_in_phase;
    reg         have_mean;
    reg  [23:0] s_max_run;

    // ---- per-sample datapath -------------------------------------------------------
    wire signed [16:0] dev   = $signed({1'b0, smp_code}) - $signed({1'b0, mean_prev});
    wire signed [19:0] acc_o = first_in_phase ? 20'sd0 : bacc[idx];
    wire signed [19:0] acc_n = acc_o + {{3{dev[16]}}, dev};
    wire signed [19:0] base  = bacc[idx];
    wire signed [20:0] drop  = {base[19], base} - {{4{dev[16]}}, dev};
    wire        [23:0] s_o   = first_in_phase ? 24'd0 : s[idx];
    wire signed [26:0] s_t   = $signed({3'b000, s_o}) + {{6{drop[20]}}, drop} - $signed({11'd0, k});
    wire        [23:0] s_n   = s_t[26] ? 24'd0 : ((s_t > 27'sd16777215) ? 24'hFFFFFF : s_t[23:0]);
    // The last sample of a scan arrives in the same cycle as scan_done: include it.
    wire               smp_ok    = smp_valid && (smp_cell < NCELLS);
    wire        [22:0] sum_total = sum + (smp_ok ? {7'd0, smp_code} : 23'd0);
    /* verilator lint_off UNUSEDSIGNAL */
    wire        [40:0] mean_full = sum_total * RECIP;
    /* verilator lint_on UNUSEDSIGNAL */
    wire               mon_upd   = smp_ok && enable && have_mean && (phase == MON);
    wire        [23:0] s_max_tot = (mon_upd && s_n > s_max_run) ? s_n : s_max_run;

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            alarm <= 1'b0; alarm_cell <= 8'd0; phase <= IDLE; rest_cnt <= 16'd0; base_cnt <= 3'd0;
            first_in_phase <= 1'b1; sum <= 23'd0; s_max <= 24'd0; s_max_run <= 24'd0;
            if (!rst_n) begin mean_prev <= 16'd0; have_mean <= 1'b0; end
        end else begin
            // -------- samples -------------------------------------------------------
            if (smp_ok) begin
                sum <= sum_total;
                if (enable && have_mean) begin
                    if (phase == BASE) begin
                        bacc[idx] <= (base_cnt == 3'd7) ? (acc_n >>> 3) : acc_n;
                    end else if (phase == MON) begin
                        s[idx] <= s_n;
                        if (s_n > s_max_run) s_max_run <= s_n;
                        if (s_n > h && !alarm) begin
                            alarm <= 1'b1;
                            alarm_cell <= smp_cell;
                        end
                    end
                end
            end
            // -------- end of scan ---------------------------------------------------------
            if (scan_done) begin
                sum <= 23'd0;
                if (scan_ok) begin
                    mean_prev <= mean_full[39:24];
                    have_mean <= 1'b1;
                end
                if (phase == MON) begin
                    s_max <= s_max_tot;
                end
                s_max_run <= 24'd0;
                if (!enable || !scan_ok || !scan_rest || bal_active || !have_mean) begin
                    phase <= IDLE; rest_cnt <= 16'd0; first_in_phase <= 1'b1;
                end else begin
                    case (phase)
                        IDLE: begin
                            if (rest_cnt + 16'd1 >= relax_scans) begin
                                phase <= BASE; base_cnt <= 3'd0; first_in_phase <= 1'b1;
                            end
                            rest_cnt <= rest_cnt + 16'd1;
                        end
                        BASE: begin
                            first_in_phase <= 1'b0;
                            if (base_cnt == 3'd7) begin
                                phase <= MON; first_in_phase <= 1'b1;
                            end
                            base_cnt <= base_cnt + 3'd1;
                        end
                        default: first_in_phase <= 1'b0;
                    endcase
                end
            end
        end
    end
endmodule
`default_nettype wire
