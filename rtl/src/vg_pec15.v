// -----------------------------------------------------------------------------
// vg_pec15 - byte-serial CRC-15 packet error code (PEC) as used on the
// LTC681x isoSPI link: polynomial 0x4599, initial value 0x0010, MSB first,
// transmitted PEC = remainder << 1. One byte per clock (8 bits unrolled).
// Check values: PEC(0x00,0x01) = 0x3D6E, PEC(0x00,0x04) = 0x07C2.
// -----------------------------------------------------------------------------
`default_nettype none
module vg_pec15 (
    input  wire        clk,
    input  wire        rst_n,
    input  wire        clear,      // restart for a new frame
    input  wire        valid,      // byte strobe
    input  wire [7:0]  data,
    output wire [15:0] pec         // PEC of all bytes since clear
);
    reg  [14:0] rem;
    reg  [14:0] next;
    integer b;
    always @* begin
        next = rem;
        for (b = 7; b >= 0; b = b - 1) begin
            if (data[b] ^ next[14])
                next = {next[13:0], 1'b0} ^ 15'h4599;
            else
                next = {next[13:0], 1'b0};
        end
    end
    always @(posedge clk) begin
        if (!rst_n || clear) rem <= 15'h0010;
        else if (valid)      rem <= next;
    end
    assign pec = {rem, 1'b0};
endmodule
`default_nettype wire
