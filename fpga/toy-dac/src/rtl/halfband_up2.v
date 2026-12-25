`timescale 1ns / 1ps
`default_nettype none

// halfband_up2
// Symmetric 15-tap halfband interpolating FIR (x2 upsample).
//
//   y[2m]   = sum h[2k]*x[m-k]   (4 symmetric products)
//   y[2m+1] = x[m-3]           (center tap h[7] = 1.0, no multiply)
//
// Architecture
// The 4 products are computed one per clock on a single shared multiplier
// (33x18, two DSP48s), since an input arrives only every IN_PERIOD_MCLK
// (>= 16) clocks. Computing them in parallel took ~1000 LUTs per instance,
// because Vivado builds constant multipliers from fabric.
//
//   cnt      stage
//   0..3     s_q <= x[k] + x[7-k], c_q <= C(2k)   (k = cnt)
//   1..4     p_q <= s_q * c_q
//   2..5     acc <= (first ? 0.5 LSB : acc) + p_q
//   6        out <= saturate(acc >>> (COEFF_W-1))  (EMIT_DELAY)
//   6+HALF   out <= x[3]
//
// The two output samples per input are evenly spaced over the input
// period, so a downstream consumer that just latches `out_data` on
// `out_valid` sees a uniform-rate stream at 2x the input rate.
//
// Coefficient design
// Hamming-windowed sinc, prototype length 15, cutoff pi/2, then
// renormalised so the FIR (even) branch has BIT-EXACT unity DC gain
// in Q1.17. CRITICAL: even a 0.01% gain mismatch between the FIR and
// passthrough polyphase branches modulates every other output sample,
// producing audible IM products that beat with the slowly-drifting
// ASRC phase trajectory. So we enforce 2*(C0+C2+C4+C6) == 131072 exactly:
//
//   C0 = h[0] = h[14] =   -960     (~ -0.007324)
//   C2 = h[2] = h[12] =  +4258     (~ +0.032486)
//   C4 = h[4] = h[10] = -18003     (~ -0.137352)
//   C6 = h[6] = h[8]  = +80241     (~ +0.612213)
//   sum check: 2*(-960 + 4258 - 18003 + 80241) = 131072  (ok)
//
//   h[7]              = 1.00000    (center tap; passthrough)
//   h[1]=h[3]=h[5]=h[9]=h[11]=h[13] = 0    (halfband property)
//
// Stopband attenuation ~70 dB. Audio-band image rejection at the cascade
// output is well below the delta-sigma modulator's in-band noise floor.

module halfband_up2 #(
    parameter integer DATA_W         = 32,
    parameter integer COEFF_W        = 18,
    // Number of clocks between consecutive in_valid pulses. Used only
    // to time the two output pulses per input. Must match the actual
    // input period or output spacing will be off.
    parameter integer IN_PERIOD_MCLK = 64,
    // Clocks from in_valid to the first output. Must be >= 6 (the
    // multiply-accumulate latency), and EMIT_DELAY + IN_PERIOD_MCLK/2
    // must be < IN_PERIOD_MCLK so the second output is not cut off.
    parameter integer EMIT_DELAY     = 6
)(
    input  wire                      clk,
    input  wire                      rst,
    input  wire                      enable,

    input  wire                      in_valid,
    input  wire signed [DATA_W-1:0]  in_data,

    output reg                       out_valid = 1'b0,
    output reg  signed [DATA_W-1:0]  out_data  = {DATA_W{1'b0}}
);

    // -- 15-tap halfband coefficients (Q1.17 signed) --
    // Renormalised so 2*(C0 + C2 + C4 + C6) = 131072 exactly. See header.
    localparam signed [COEFF_W-1:0] C0 =   -18'sd960;     // ~ -0.007324
    localparam signed [COEFF_W-1:0] C2 =  +18'sd4258;     // ~ +0.032486
    localparam signed [COEFF_W-1:0] C4 =  -18'sd18003;    // ~ -0.137352
    localparam signed [COEFF_W-1:0] C6 =  +18'sd80241;    // ~ +0.612213

    localparam integer HALF      = IN_PERIOD_MCLK / 2;
    localparam integer EMIT_LAST = EMIT_DELAY + HALF;
    localparam integer CNT_W     = $clog2(EMIT_LAST + 2);

    initial begin
        if (EMIT_DELAY < 6 || EMIT_LAST >= IN_PERIOD_MCLK) begin
            $display("ERROR halfband_up2.v: EMIT_DELAY=%0d does not fit IN_PERIOD_MCLK=%0d",
                     EMIT_DELAY, IN_PERIOD_MCLK);
            $finish;
        end
    end

    // -- Input history (input rate) --
    // Prototype tap indices are at the output rate; history is at the input
    // rate. Thus h[2k] multiplies x_sr[k], and h[7] selects x_sr[3].
    reg signed [DATA_W-1:0] x_sr [0:7];
    integer i;
    initial for (i = 0; i < 8; i = i + 1) x_sr[i] = {DATA_W{1'b0}};
    always @(posedge clk) begin
        if (rst) begin
            for (i = 0; i < 8; i = i + 1) x_sr[i] <= {DATA_W{1'b0}};
        end else if (enable && in_valid) begin
            x_sr[0] <= in_data;
            for (i = 1; i < 8; i = i + 1) x_sr[i] <= x_sr[i-1];
        end
    end

    // -- Shared multiply-accumulate --
    // cnt is the number of clocks since the last in_valid was taken.
    reg [CNT_W-1:0] cnt    = {CNT_W{1'b0}};
    reg             active = 1'b0;

    wire [2:0] k_lo = {1'b0, cnt[1:0]};
    wire [2:0] k_hi = 3'd7 - k_lo;

    reg signed [DATA_W:0]     s_q = {(DATA_W+1){1'b0}};
    reg signed [COEFF_W-1:0]  c_q = {COEFF_W{1'b0}};
    (* use_dsp = "yes" *)
    reg signed [DATA_W+COEFF_W:0]   p_q = {(DATA_W+COEFF_W+1){1'b0}};
    // Two guard bits over the 4 product terms.
    reg signed [DATA_W+COEFF_W+2:0] acc = {(DATA_W+COEFF_W+3){1'b0}};
    reg s_v = 1'b0, s_first = 1'b0, p_v = 1'b0, p_first = 1'b0;

    // Round-to-nearest: start from 0.5 LSB of the final right shift.
    localparam signed [DATA_W+COEFF_W+2:0] ROUND =
        {{(DATA_W+COEFF_W+2){1'b0}}, 1'b1} << (COEFF_W-2);

    always @(posedge clk) begin
        if (rst) begin
            s_v <= 1'b0; s_first <= 1'b0;
            p_v <= 1'b0; p_first <= 1'b0;
        end else begin
            s_v <= active && (cnt < 4); s_first <= (cnt == 0);
            p_v <= s_v;                 p_first <= s_first;
        end
    end

    always @(posedge clk) begin
        s_q <= x_sr[k_lo] + x_sr[k_hi];
        case (cnt[1:0])
            2'd0:    c_q <= C0;
            2'd1:    c_q <= C2;
            2'd2:    c_q <= C4;
            default: c_q <= C6;
        endcase
        p_q <= s_q * c_q;
        if (p_v)
            acc <= (p_first ? ROUND : acc) + p_q;
    end

    // -- Saturate --
    // y_full overflows DATA_W bits when its top 5 bits are not all equal.
    wire signed [DATA_W+3:0] y_full = acc >>> (COEFF_W-1);
    wire                     y_neg  = y_full[DATA_W+3];
    wire                     y_ovf  = (y_full[DATA_W+3:DATA_W-1] != {5{y_neg}});
    wire signed [DATA_W-1:0] y_even =
        y_ovf ? {y_neg, {(DATA_W-1){~y_neg}}} : y_full[DATA_W-1:0];

    // -- Emission --
    always @(posedge clk) begin
        if (rst || !enable) begin
            cnt       <= {CNT_W{1'b0}};
            active    <= 1'b0;
            out_valid <= 1'b0;
            out_data  <= {DATA_W{1'b0}};
        end else begin
            out_valid <= 1'b0;

            if (active && cnt == EMIT_DELAY[CNT_W-1:0]) begin
                out_valid <= 1'b1;
                out_data  <= y_even;
            end else if (active && cnt == EMIT_LAST[CNT_W-1:0]) begin
                out_valid <= 1'b1;
                out_data  <= x_sr[3];   // center tap
                active    <= 1'b0;      // done with this input
            end

            // Each in_valid restarts the schedule, even mid-emission, so a
            // glitch in the input rate is handled by re-syncing.
            if (in_valid) begin
                cnt    <= {CNT_W{1'b0}};
                active <= 1'b1;
            end else if (active) begin
                cnt <= cnt + 1'b1;
            end
        end
    end

endmodule

`default_nettype wire
