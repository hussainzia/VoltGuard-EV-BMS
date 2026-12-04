// -----------------------------------------------------------------------------
// vg_safety_monitor - VoltGuard hardware safety monitor (top level).
//
// An always-on companion to the BMS microcontroller. It receives the same AFE
// data stream and the current samples, and independently drives `fault_n`
// (active-low) to the contactor driver when:
//   * a cell is over/under voltage (debounced)
//   * the pack current exceeds the hardware over-current limit
//   * the cell-deviation CUSUM sees a sagging cell at rest (ISC safety net)
//   * the AFE link keeps failing its PEC check
//   * the MCU stops kicking the windowed watchdog
// Every source can be masked through FAULT_EN; flags are sticky until cleared.
//
// APB3 slave register map (32-bit, byte addresses):
//   0x00 ID          RO   0x5647_534D ("VGSM")
//   0x04 CTRL        RW   [0] enable  [1] bal_active  [2] wdt_enable
//   0x08 STATUS      RO   [0] ov [1] uv [2] oc [3] dev_alarm [4] wdt_expired
//                         [5] comm_fault [6] early_kick [9:8] cusum phase
//   0x0C CLEAR       WO   write 1 to clear: [0] window cmp [1] oc [2] cusum [3] wdt [4] comm
//   0x10 OV_TH       RW   [15:0] code (100 uV/LSB)
//   0x14 UV_TH       RW   [15:0]
//   0x18 DEB_N       RW   [2:0] debounce scans
//   0x1C OC          RW   [15:0] |I| threshold (0.1 A/LSB)  [23:16] samples
//   0x20 DEV_K       RW   [15:0]
//   0x24 DEV_H       RW   [23:0]
//   0x28 RELAX       RW   [15:0] rest scans before baselining
//   0x2C I_REST      RW   [15:0] rest current threshold (0.1 A/LSB)
//   0x30 ALARM_CELL  RO   [7:0] first OV/UV cell [15:8] CUSUM cell [16] ov/uv valid
//   0x34 MEAN        RO   [15:0] mean cell code of the last scan
//   0x38 PEC_ERR     RO   [15:0] PEC error count
//   0x3C WDT_KICK    WO   write 0xA5
//   0x40 WDT_TIMEOUT RW   [15:0] ticks
//   0x44 WDT_WINMIN  RW   [15:0] ticks
//   0x48 FAULT_EN    RW   [5:0] which flags drive fault_n (reset: all)
//   0x4C S_MAX       RO   [23:0] largest CUSUM statistic in the last scan
//   0x50 COMM_LIMIT  RW   [7:0] consecutive bad scans before comm_fault
// -----------------------------------------------------------------------------
`default_nettype none
module vg_safety_monitor #(
    parameter NCELLS = 96,
    parameter WDT_PRESC = 10
) (
    input  wire               clk,
    input  wire               rst_n,
    // APB3 slave
    input  wire               psel,
    input  wire               penable,
    input  wire               pwrite,
    input  wire [7:0]         paddr,
    /* verilator lint_off UNUSEDSIGNAL */
    input  wire [31:0]        pwdata,     // [31:24] unused by this register map
    /* verilator lint_on UNUSEDSIGNAL */
    output reg  [31:0]        prdata,
    output wire               pready,
    output wire               pslverr,
    // AFE byte stream (from the SPI / isoSPI receiver)
    input  wire               scan_start,
    input  wire               byte_valid,
    input  wire [7:0]         byte_data,
    // current sensor samples
    input  wire               i_valid,
    input  wire signed [15:0] i_sample,
    // outputs
    output wire               fault_n,
    output wire               irq
);
    assign pready  = 1'b1;
    assign pslverr = 1'b0;

    // ------------------------------------------------------------ registers
    reg        en, bal_active, wdt_en;
    reg [15:0] ov_th, uv_th, oc_th, dev_k, relax, i_rest, wdt_timeout, wdt_winmin;
    reg [2:0]  deb_n;
    reg [7:0]  oc_n, comm_limit;
    reg [23:0] dev_h;
    reg [5:0]  fault_en;
    reg [4:0]  clr;
    reg        kick;

    wire wr = psel && penable && pwrite;
    always @(posedge clk) begin
        if (!rst_n) begin
            en <= 1'b0; bal_active <= 1'b0; wdt_en <= 1'b0;
            ov_th <= 16'd42500;     // 4.25 V
            uv_th <= 16'd28000;     // 2.80 V
            deb_n <= 3'd3;
            oc_th <= 16'd6000;      // 600 A
            oc_n  <= 8'd10;
            dev_k <= 16'd30;        // 3 mV per scan
            dev_h <= 24'd2000;      // 200 mV*scans
            relax <= 16'd180;       // 30 min at 10 s scans
            i_rest <= 16'd20;       // 2 A
            wdt_timeout <= 16'd200;
            wdt_winmin  <= 16'd2;
            fault_en <= 6'h3F;
            comm_limit <= 8'd5;
            clr <= 5'd0; kick <= 1'b0;
        end else begin
            clr <= 5'd0;
            kick <= 1'b0;
            if (wr) begin
                case (paddr)
                    8'h04: begin en <= pwdata[0]; bal_active <= pwdata[1]; wdt_en <= pwdata[2]; end
                    8'h0C: clr <= pwdata[4:0];
                    8'h10: ov_th <= pwdata[15:0];
                    8'h14: uv_th <= pwdata[15:0];
                    8'h18: deb_n <= pwdata[2:0];
                    8'h1C: begin oc_th <= pwdata[15:0]; oc_n <= pwdata[23:16]; end
                    8'h20: dev_k <= pwdata[15:0];
                    8'h24: dev_h <= pwdata[23:0];
                    8'h28: relax <= pwdata[15:0];
                    8'h2C: i_rest <= pwdata[15:0];
                    8'h3C: kick <= (pwdata[7:0] == 8'hA5);
                    8'h40: wdt_timeout <= pwdata[15:0];
                    8'h44: wdt_winmin <= pwdata[15:0];
                    8'h48: fault_en <= pwdata[5:0];
                    8'h50: comm_limit <= pwdata[7:0];
                    default: ;
                endcase
            end
        end
    end

    // ---------------------------------------------------------- datapath
    wire        smp_valid, scan_done, scan_ok;
    wire [7:0]  smp_cell;
    wire [15:0] smp_code, pec_err_count;

    vg_afe_rx #(.NCELLS(NCELLS)) u_rx (
        .clk(clk), .rst_n(rst_n), .scan_start(scan_start), .byte_valid(byte_valid), .byte_data(byte_data),
        .smp_valid(smp_valid), .smp_cell(smp_cell), .smp_code(smp_code), .scan_done(scan_done),
        .scan_ok(scan_ok),
        /* verilator lint_off PINCONNECTEMPTY */
        .pec_error(),   // per-frame pulse; the monitor uses scan_ok and the counter
        /* verilator lint_on PINCONNECTEMPTY */
        .pec_err_count(pec_err_count)
    );

    wire ov, uv, first_valid;
    wire [7:0] first_cell;
    vg_window_cmp #(.NCELLS(NCELLS)) u_win (
        .clk(clk), .rst_n(rst_n), .clear(clr[0]), .smp_valid(smp_valid && en), .smp_cell(smp_cell),
        .smp_code(smp_code), .ov_th(ov_th), .uv_th(uv_th), .deb_n(deb_n),
        .ov_flag(ov), .uv_flag(uv), .first_cell(first_cell), .first_valid(first_valid)
    );

    wire oc, scan_rest;
    vg_oc_monitor u_oc (
        .clk(clk), .rst_n(rst_n), .clear(clr[1]), .scan_start(scan_start), .i_valid(i_valid && en),
        .i_sample(i_sample), .oc_th(oc_th), .oc_n(oc_n), .i_rest(i_rest), .oc_flag(oc), .scan_rest(scan_rest)
    );

    wire        dev_alarm;
    wire [7:0]  dev_cell;
    wire [15:0] mean_prev;
    wire [1:0]  phase;
    wire [23:0] s_max;
    vg_dev_cusum #(.NCELLS(NCELLS)) u_dev (
        .clk(clk), .rst_n(rst_n), .clear(clr[2]), .enable(en), .bal_active(bal_active),
        .smp_valid(smp_valid), .smp_cell(smp_cell), .smp_code(smp_code), .scan_done(scan_done),
        .scan_ok(scan_ok), .scan_rest(scan_rest), .k(dev_k), .h(dev_h), .relax_scans(relax),
        .alarm(dev_alarm), .alarm_cell(dev_cell), .mean_prev(mean_prev), .phase(phase), .s_max(s_max)
    );

    wire wdt_expired, early_kick;
    vg_watchdog #(.PRESC(WDT_PRESC)) u_wdt (
        .clk(clk), .rst_n(rst_n), .clear(clr[3]), .enable(wdt_en), .kick(kick),
        .win_min(wdt_winmin), .timeout(wdt_timeout), .expired(wdt_expired), .early_kick(early_kick)
    );

    // AFE communication supervision: consecutive scans with PEC errors.
    reg [7:0] bad_scans;
    reg       comm_fault;
    always @(posedge clk) begin
        if (!rst_n || clr[4]) begin
            bad_scans <= 8'd0; comm_fault <= 1'b0;
        end else if (scan_done && en) begin
            if (!scan_ok) begin
                bad_scans <= (bad_scans == 8'hFF) ? bad_scans : bad_scans + 8'd1;
                if (bad_scans + 8'd1 >= comm_limit) comm_fault <= 1'b1;
            end else begin
                bad_scans <= 8'd0;
            end
        end
    end

    wire [5:0] flags = {comm_fault, wdt_expired, dev_alarm, oc, uv, ov};
    assign fault_n = ~|(flags & fault_en);
    assign irq     = |flags;

    // ------------------------------------------------------------- readback
    always @* begin
        case (paddr)
            8'h00: prdata = 32'h5647534D;
            8'h04: prdata = {29'd0, wdt_en, bal_active, en};
            8'h08: prdata = {22'd0, phase, 1'b0, early_kick, comm_fault, wdt_expired, dev_alarm, oc, uv, ov};
            8'h10: prdata = {16'd0, ov_th};
            8'h14: prdata = {16'd0, uv_th};
            8'h18: prdata = {29'd0, deb_n};
            8'h1C: prdata = {8'd0, oc_n, oc_th};
            8'h20: prdata = {16'd0, dev_k};
            8'h24: prdata = {8'd0, dev_h};
            8'h28: prdata = {16'd0, relax};
            8'h2C: prdata = {16'd0, i_rest};
            8'h30: prdata = {15'd0, first_valid, dev_cell, first_cell};
            8'h34: prdata = {16'd0, mean_prev};
            8'h38: prdata = {16'd0, pec_err_count};
            8'h40: prdata = {16'd0, wdt_timeout};
            8'h44: prdata = {16'd0, wdt_winmin};
            8'h48: prdata = {26'd0, fault_en};
            8'h4C: prdata = {8'd0, s_max};
            8'h50: prdata = {24'd0, comm_limit};
            default: prdata = 32'd0;
        endcase
    end
endmodule
`default_nettype wire
