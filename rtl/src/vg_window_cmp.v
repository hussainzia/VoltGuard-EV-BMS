// -----------------------------------------------------------------------------
// vg_window_cmp - per-cell over/under-voltage comparators with debounce.
// A condition must be present in `deb_n` consecutive scans of the same cell
// before the sticky flag is raised, so a single noisy sample cannot trip it.
// -----------------------------------------------------------------------------
`default_nettype none
module vg_window_cmp #(
    parameter NCELLS = 96
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,          // clears sticky flags and counters
    input  wire        smp_valid,
    input  wire [7:0]  smp_cell,
    input  wire [15:0] smp_code,
    input  wire [15:0] ov_th,
    input  wire [15:0] uv_th,
    input  wire [2:0]  deb_n,
    output reg         ov_flag,
    output reg         uv_flag,
    output reg  [7:0]  first_cell,
    output reg         first_valid
);
    localparam IW = $clog2(NCELLS);
    wire [IW-1:0] idx = smp_cell[IW-1:0];
    // Counters packed into vectors so a clear is a single assignment.
    reg [3*NCELLS-1:0] ov_cnt;
    reg [3*NCELLS-1:0] uv_cnt;
    wire ov_now = smp_code > ov_th;
    wire uv_now = smp_code < uv_th;
    wire [2:0] ov_c = ov_cnt[idx*3 +: 3];
    wire [2:0] uv_c = uv_cnt[idx*3 +: 3];

    always @(posedge clk) begin
        if (!rst_n || clear) begin
            ov_cnt <= {3*NCELLS{1'b0}};
            uv_cnt <= {3*NCELLS{1'b0}};
            ov_flag <= 1'b0; uv_flag <= 1'b0; first_cell <= 8'd0; first_valid <= 1'b0;
        end else if (smp_valid && smp_cell < NCELLS) begin
            ov_cnt[idx*3 +: 3] <= ov_now ? ((ov_c == 3'd7) ? 3'd7 : ov_c + 3'd1) : 3'd0;
            uv_cnt[idx*3 +: 3] <= uv_now ? ((uv_c == 3'd7) ? 3'd7 : uv_c + 3'd1) : 3'd0;
            if (ov_now && (ov_c + 3'd1 >= deb_n)) begin
                ov_flag <= 1'b1;
                if (!first_valid) begin first_cell <= smp_cell; first_valid <= 1'b1; end
            end
            if (uv_now && (uv_c + 3'd1 >= deb_n)) begin
                uv_flag <= 1'b1;
                if (!first_valid) begin first_cell <= smp_cell; first_valid <= 1'b1; end
            end
        end
    end
endmodule
`default_nettype wire
