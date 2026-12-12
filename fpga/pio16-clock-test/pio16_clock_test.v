`timescale 1ns / 1ps
`default_nettype none

// pio16_clock_test — throwaway check that Cmod S7 pin pio16 (P14,
// IO_L11P_T1_SRCC_14) works as a dedicated clock input.
//
// Feed a 25 MHz, 3.3 V square wave into pio16. The pin goes through an
// explicit IBUF into a BUFG, and the constraints do NOT relax
// CLOCK_DEDICATED_ROUTE, so placement fails with an error if P14 cannot
// reach the global clock network on a dedicated route. A clean build is
// therefore already half the answer; the outputs below are the other half.
//
//   led[0] (E2)  : 1 Hz blink, 50 % duty   (25 MHz / 25,000,000)
//   led[1] (K1)  : on whenever the design is configured
//   pio1   (L1)  : 1 MHz  (25 MHz / 25; 12 high / 13 low cycles = 48 % duty)
//   pio2   (M4)  : 100 kHz (25 MHz / 250, 50 % duty)
//
// No reset, no MMCM: everything runs straight off the BUFG output.

module pio16_clock_test (
    input  wire       pio16,     // 25 MHz external clock
    output reg  [1:0] led  = 2'b10,
    output reg        pio1 = 1'b0,
    output reg        pio2 = 1'b0
);

wire clk_ibuf;
wire clk;

IBUF clk_ibuf_inst (.I(pio16), .O(clk_ibuf));
BUFG clk_bufg_inst (.I(clk_ibuf), .O(clk));

// 1 Hz: toggle every 12,500,000 cycles.
reg [23:0] cnt_1hz = 24'd0;
always @(posedge clk) begin
    if (cnt_1hz == 24'd12_499_999) begin
        cnt_1hz <= 24'd0;
        led[0]  <= ~led[0];
    end else begin
        cnt_1hz <= cnt_1hz + 24'd1;
    end
    led[1] <= 1'b1;
end

// 1 MHz: 25-cycle period, high for 12 cycles.
reg [4:0] cnt_1mhz = 5'd0;
always @(posedge clk) begin
    cnt_1mhz <= (cnt_1mhz == 5'd24) ? 5'd0 : cnt_1mhz + 5'd1;
    pio1     <= (cnt_1mhz < 5'd12);
end

// 100 kHz: toggle every 125 cycles.
reg [6:0] cnt_100k = 7'd0;
always @(posedge clk) begin
    if (cnt_100k == 7'd124) begin
        cnt_100k <= 7'd0;
        pio2     <= ~pio2;
    end else begin
        cnt_100k <= cnt_100k + 7'd1;
    end
end

endmodule

`default_nettype wire
