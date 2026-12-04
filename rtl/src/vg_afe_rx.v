// -----------------------------------------------------------------------------
// vg_afe_rx - checks cell-voltage register groups received from the AFE chain
// and turns them into a stream of (cell index, 16-bit code) samples.
//
// Frame format (LTC681x RDCVx response): 6 data bytes = 3 cell codes, little
// endian, 100 uV/LSB, followed by the 2-byte PEC (MSB first). Frames of one
// scan arrive in cell order; `scan_start` marks the beginning of a scan.
// A frame with a PEC error is dropped and marks the whole scan invalid, so the
// deviation monitor never computes statistics on a partial scan.
// Bytes come from an SPI/isoSPI receiver: at most one byte every 4 clocks.
// -----------------------------------------------------------------------------
`default_nettype none
module vg_afe_rx #(
    parameter NCELLS = 96
) (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        scan_start,
    input  wire        byte_valid,
    input  wire [7:0]  byte_data,
    output reg         smp_valid,
    output reg  [7:0]  smp_cell,
    output reg  [15:0] smp_code,
    output reg         scan_done,      // pulse after the last cell of a scan
    output reg         scan_ok,        // with scan_done: every frame passed PEC
    output reg         pec_error,      // pulse per bad frame
    output reg  [15:0] pec_err_count
);
    reg [2:0]  byte_idx;           // 0..7 within a frame
    reg [7:0]  buf0, buf1, buf2, buf3, buf4, buf5, pec_hi;
    reg [7:0]  base_cell;          // first cell of the current frame
    reg        scan_bad;
    reg [1:0]  emit;               // emitting the 3 samples of a good frame
    wire [15:0] pec;

    vg_pec15 u_pec (
        .clk(clk), .rst_n(rst_n),
        .clear(scan_start || (byte_valid && byte_idx == 3'd7)),
        .valid(byte_valid && byte_idx < 3'd6), .data(byte_data), .pec(pec)
    );

    always @(posedge clk) begin
        if (!rst_n) begin
            byte_idx <= 3'd0; base_cell <= 8'd0; scan_bad <= 1'b0; emit <= 2'd0;
            smp_valid <= 1'b0; smp_cell <= 8'd0; smp_code <= 16'd0;
            scan_done <= 1'b0; scan_ok <= 1'b0; pec_error <= 1'b0; pec_err_count <= 16'd0;
            buf0 <= 8'd0; buf1 <= 8'd0; buf2 <= 8'd0; buf3 <= 8'd0; buf4 <= 8'd0; buf5 <= 8'd0; pec_hi <= 8'd0;
        end else begin
            smp_valid <= 1'b0;
            scan_done <= 1'b0;
            pec_error <= 1'b0;
            if (scan_start) begin
                byte_idx <= 3'd0; base_cell <= 8'd0; scan_bad <= 1'b0; emit <= 2'd0;
            end else begin
                // ---- emit the three samples of the last good frame ------------
                if (emit != 2'd0) begin
                    smp_valid <= 1'b1;
                    case (emit)
                        2'd1: begin smp_cell <= base_cell;        smp_code <= {buf1, buf0}; end
                        2'd2: begin smp_cell <= base_cell + 8'd1; smp_code <= {buf3, buf2}; end
                        default: begin smp_cell <= base_cell + 8'd2; smp_code <= {buf5, buf4}; end
                    endcase
                    if (emit == 2'd3) begin
                        emit <= 2'd0;
                        base_cell <= base_cell + 8'd3;
                        if (base_cell + 8'd3 >= NCELLS) begin
                            scan_done <= 1'b1;
                            scan_ok <= !scan_bad;
                        end
                    end else begin
                        emit <= emit + 2'd1;
                    end
                end
                // ---- receive bytes ----------------------------------------------
                if (byte_valid) begin
                    case (byte_idx)
                        3'd0: buf0 <= byte_data;
                        3'd1: buf1 <= byte_data;
                        3'd2: buf2 <= byte_data;
                        3'd3: buf3 <= byte_data;
                        3'd4: buf4 <= byte_data;
                        3'd5: buf5 <= byte_data;
                        3'd6: pec_hi <= byte_data;
                        default: begin
                            if ({pec_hi, byte_data} == pec) begin
                                emit <= 2'd1;
                            end else begin
                                pec_error <= 1'b1;
                                scan_bad <= 1'b1;
                                if (pec_err_count != 16'hFFFF) pec_err_count <= pec_err_count + 16'd1;
                                base_cell <= base_cell + 8'd3;      // skip this group
                                if (base_cell + 8'd3 >= NCELLS) begin
                                    scan_done <= 1'b1;
                                    scan_ok <= 1'b0;
                                end
                            end
                        end
                    endcase
                    byte_idx <= byte_idx + 3'd1;     // wraps 7 -> 0
                end
            end
        end
    end
endmodule
`default_nettype wire
