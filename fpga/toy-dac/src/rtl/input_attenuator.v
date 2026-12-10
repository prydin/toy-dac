`timescale 1ns / 1ps
`default_nettype none

// Fixed pre-filter headroom attenuator (0, 1, 2 or 3.2 dB).
//
// The attenuation code is written in another clock domain. It is held stable
// by the writer and accompanied by a toggle that changes whenever the code is
// written; the code is only adopted after the toggle has been synchronized, so
// an intermediate two-bit value never persists.
//
// The datapath is combinational so the existing valid/ready timing is
// unchanged. Gains are Q23 and below unity, so |out| <= |in| after
// round-half-up and no saturation is needed. Code 0 passes data through
// unchanged. A change of setting takes effect immediately (no ramp).
module input_attenuator #(
    parameter integer WIDTH = 32
)(
    input  wire                    clk,
    input  wire                    rst,
    input  wire [1:0]              atten_async,
    input  wire                    atten_update_toggle_async,
    input  wire signed [WIDTH-1:0] in_left,
    input  wire signed [WIDTH-1:0] in_right,
    output wire signed [WIDTH-1:0] out_left,
    output wire signed [WIDTH-1:0] out_right,
    output reg  [1:0]              atten = 2'd0
);

    reg [1:0] atten_meta = 2'd0;
    reg [1:0] atten_sync = 2'd0;
    reg       update_meta = 1'b0;
    reg       update_sync = 1'b0;
    reg       update_sync_d = 1'b0;
    reg       update_seen = 1'b0;

    always @(posedge clk) begin
        atten_meta    <= atten_async;
        atten_sync    <= atten_meta;
        update_meta   <= atten_update_toggle_async;
        update_sync   <= update_meta;
        update_sync_d <= update_sync;

        // rst is the sclk pipeline reset, which also fires on clock-family
        // switches while the writer keeps its value. Force a recapture once
        // reset is released so the setting survives that reset.
        if (rst) begin
            update_seen <= ~update_sync_d;
            atten       <= atten_sync;
        end else if (update_sync_d != update_seen) begin
            update_seen <= update_sync_d;
            atten       <= atten_sync;
        end
    end

    // round(10^(-dB/20) * 2^23)
    reg [23:0] gain_q23;
    always @(*) begin
        case (atten)
            2'd1:    gain_q23 = 24'd7476355;   // -1 dB
            2'd2:    gain_q23 = 24'd6663308;   // -2 dB
            2'd3:    gain_q23 = 24'd5803499;   // -3.2 dB
            default: gain_q23 = 24'd8388608;   //  0 dB (unused, bypassed)
        endcase
    end

    localparam integer PROD_W = WIDTH + 25;
    localparam signed [PROD_W-1:0] ROUND = {{(PROD_W-23){1'b0}}, 1'b1, 22'd0};

    wire signed [24:0] gain_s = $signed({1'b0, gain_q23});
    wire signed [PROD_W-1:0] prod_left  = in_left  * gain_s + ROUND;
    wire signed [PROD_W-1:0] prod_right = in_right * gain_s + ROUND;

    assign out_left  = (atten == 2'd0) ? in_left  : prod_left [WIDTH+22:23];
    assign out_right = (atten == 2'd0) ? in_right : prod_right[WIDTH+22:23];

endmodule

`default_nettype wire
