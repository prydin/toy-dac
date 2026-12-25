`timescale 1ns / 1ps
`default_nettype none

// -----------------------------------------------------------------------------
// dds — IP-free replacement for the Xilinx DDS Compiler instance.
//
// Generates a fixed ~1 kHz sine wave at the aclk rate.
//
//   Phase accumulator : 32 bits
//   Increment         : round(2^32 * TONE_HZ / selected clock frequency)
//   Sine table        : 1024 entries × 18-bit signed (full period, no quarter-
//                       wave folding — simple and small enough for a single
//                       block-RAM or distributed-RAM inferral)
//   Output            : sign-extended/scaled to 26-bit signed in tdata[25:0],
//                       upper 6 bits zero — bit-compatible with the IP that
//                       was previously instantiated here.
//   tvalid            : tied high (one new sample per aclk, same as the IP
//                       was configured for).
//
// The downstream code in root.v takes tdata[25:0] and left-shifts it by 6
// into the 32-bit modulator input.  The LUT is scaled to 90% of its
// natural full-scale value, producing a 90% peak-FS tone.
// -----------------------------------------------------------------------------
`default_nettype none

module dds #(
    parameter integer ACLK_HZ = 54_000_000,
    parameter integer TONE_HZ = 1_000,
    parameter integer ACLK_HZ_48 = ACLK_HZ
)(
    input  wire         aclk,
    input  wire         family_48,
    output wire         m_axis_data_tvalid,
    output wire [31:0]  m_axis_data_tdata
);

    localparam [31:0] PHASE_INC =
        (((64'd1 << 32) * TONE_HZ) + (ACLK_HZ / 2)) / ACLK_HZ;
    localparam [31:0] PHASE_INC_48 =
        (((64'd1 << 32) * TONE_HZ) + (ACLK_HZ_48 / 2)) / ACLK_HZ_48;

    reg [31:0] phase = 32'd0;

    always @(posedge aclk) begin
        phase <= phase + (family_48 ? PHASE_INC_48 : PHASE_INC);
    end

    // 1024-entry × 18-bit signed sine LUT, populated at elaboration time.
    // Ask for block RAM: Vivado otherwise builds the table from ~500 LUTs.
    // In the full design this only works with the synthesis option
    // -max_bram 110. Early in synthesis Vivado overestimates block RAM use
    // (102 RAMB18 of 90) and then moves this table back to LUTs.
    (* rom_style = "block" *) reg signed [17:0] sine_lut [0:1023];
    integer i;
    real    pi;
    initial begin
        pi = 3.14159265358979323846;
        for (i = 0; i < 1024; i = i + 1) begin
            // 90% of 18-bit full-scale: ±117964
            sine_lut[i] = $rtoi($sin(2.0 * pi * i / 1024.0) * 117964.0);
        end
    end

    // Phase-to-amplitude with LINEAR INTERPOLATION.
    // A bare 10-bit-address lookup truncates the 32-bit phase to its top
    // 10 bits, producing phase-truncation spurs at only ~ -6.02*10 = -60
    // dBc — a visible comb on the analyzer. Interpolating between the two
    // straddling LUT entries with the next 12 fractional phase bits lifts
    // the effective phase resolution toward the full accumulator width;
    // the residual (2nd-order interpolation error over a 1024-point table)
    // sits near -100 dBc, clean enough to use as a jitter/spur reference.
    wire [9:0]  addr0 = phase[31:22];
    wire [9:0]  addr1 = addr0 + 10'd1;      // wraps mod 1024 (sine is periodic)
    wire [11:0] frac  = phase[21:10];       // 12-bit fraction between entries

    reg signed [17:0] s0     = 18'sd0;
    reg signed [17:0] s1     = 18'sd0;
    reg        [11:0] frac_q = 12'd0;
    always @(posedge aclk) begin
        s0     <= sine_lut[addr0];
        s1     <= sine_lut[addr1];
        frac_q <= frac;
    end

    // interp = s0 + (s1 - s0) * frac_q / 2^12   (Q12 fractional blend)
    wire signed [18:0] diff   = s1 - s0;
    wire signed [31:0] prod   = diff * $signed({1'b0, frac_q});
    wire signed [17:0] interp = s0 + (prod >>> 12);

    reg signed [17:0] sine_q = 18'sd0;
    always @(posedge aclk) begin
        sine_q <= interp;
    end

    // Scale the 18-bit signed sample up to full-scale 26-bit signed by
    // left-shifting 8 (= x256).  root.v then left-shifts by 6 more, yielding
    // approximately ±1932722176 in the 32-bit modulator input (~90% FS).
    // Upper 6 bits of tdata are zero, matching the IP's 26-in-32 packing.
    wire signed [25:0] sine_26 = {sine_q, 8'b0};

    assign m_axis_data_tdata  = {6'b0, sine_26};
    assign m_axis_data_tvalid = 1'b1;

endmodule

`default_nettype wire
