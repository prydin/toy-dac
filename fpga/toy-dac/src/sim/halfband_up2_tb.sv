`timescale 1ns / 1ps
`default_nettype none

module halfband_up2_checker #(
    parameter integer PERIOD = 64
) (
    output reg done = 0
);
    localparam integer INPUTS = 512;
    reg clk = 0;
    always #5 clk = ~clk;
    reg rst = 1;
    reg in_valid = 0;
    reg signed [31:0] in_data = 0;
    wire out_valid;
    wire signed [31:0] out_data;
    integer input_index = 0, cycle_index = 0;
    integer produced = 0, received = 0, cycle = 0, last_output = -1;
    integer seed = 42;
    integer phase, tap, shift_index;
    longint signed history [0:14];
    longint signed coefficients [0:14] = '{
        -960, 0, 4258, 0, -18003, 0, 80241, 131072,
        80241, 0, -18003, 0, 4258, 0, -960
    };
    longint signed total, rounded;
    reg signed [31:0] expected [0:2*INPUTS-1];
    integer clips = 0;

    halfband_up2 #(.IN_PERIOD_MCLK(PERIOD)) dut (
        .clk(clk), .rst(rst), .enable(1'b1),
        .in_valid(in_valid), .in_data(in_data),
        .out_valid(out_valid), .out_data(out_data)
    );

    initial begin
        for (tap = 0; tap < 15; tap = tap + 1) history[tap] = 0;
        repeat (4) @(negedge clk);
        rst = 0;
    end

    always @(negedge clk) begin
        if (!rst && !done) begin
            in_valid = 0;
            if (cycle_index == 0 && input_index < INPUTS) begin
                in_valid = 1;
                if (input_index == 0) in_data = 32'sh40000000;
                else if (input_index < 32) in_data = 0;
                else if (input_index < 80) in_data = 32'sh7fffffff;
                else if (input_index < 128) in_data = 32'sh80000000;
                else if (input_index < 256)
                    in_data = (input_index % 4 < 2) ? 32'sh80000000 : 32'sh7fffffff;
                else in_data = $random(seed);
                input_index = input_index + 1;
            end
            cycle_index = (cycle_index + 1) % PERIOD;
            if (out_valid) begin
                if (received >= produced || out_data !== expected[received])
                    $fatal(1, "PERIOD=%0d sample=%0d actual=%h expected=%h",
                           PERIOD, received, out_data, expected[received]);
                if (last_output >= 0 && cycle - last_output != PERIOD / 2)
                    $fatal(1, "PERIOD=%0d output gap=%0d", PERIOD, cycle - last_output);
                last_output = cycle;
                received = received + 1;
                if (received == 2 * INPUTS) begin
                    if (clips == 0) $fatal(1, "Saturation was not exercised");
                    $display("PASS halfband_up2 PERIOD=%0d: %0d samples, %0d clips",
                             PERIOD, received, clips);
                    done = 1;
                end
            end
            cycle = cycle + 1;
        end
    end

    // Golden model: insert a zero after each input, then convolve with the
    // full 15-tap prototype. No polyphase indices or DUT internals are used.
    always @(posedge clk) begin
        if (!rst && in_valid) begin
            for (phase = 0; phase < 2; phase = phase + 1) begin
                for (shift_index = 14; shift_index > 0; shift_index = shift_index - 1)
                    history[shift_index] = history[shift_index-1];
                history[0] = (phase == 0) ? $signed(in_data) : 0;
                total = 0;
                for (tap = 0; tap < 15; tap = tap + 1)
                    total = total + coefficients[tap] * history[tap];
                rounded = (total + 65536) >>> 17;
                if (rounded > 2147483647) begin
                    expected[produced] = 32'sh7fffffff;
                    clips = clips + 1;
                end else if (rounded < -64'sd2147483648) begin
                    expected[produced] = 32'sh80000000;
                    clips = clips + 1;
                end else expected[produced] = rounded[31:0];
                produced = produced + 1;
            end
        end
    end
endmodule

module halfband_up2_tb;
    wire done64, done32, done16;
    halfband_up2_checker #(.PERIOD(64)) c64 (.done(done64));
    halfband_up2_checker #(.PERIOD(32)) c32 (.done(done32));
    halfband_up2_checker #(.PERIOD(16)) c16 (.done(done16));
    initial begin
        wait (done64 && done32 && done16);
        $display("PASS halfband_up2_tb: all cascade input periods match zero-stuffed convolution");
        $finish;
    end
    initial begin
        #1_000_000;
        $fatal(1, "halfband_up2_tb timeout");
    end
endmodule

`default_nettype wire
