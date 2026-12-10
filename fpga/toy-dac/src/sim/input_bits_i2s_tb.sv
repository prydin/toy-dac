`timescale 1ns / 1ps
`default_nettype none

module input_bits_i2s_tb;
    reg clk = 0, mclk = 0, rst = 1;
    always #5 clk = ~clk;
    always #7 mclk = ~mclk;
    reg bclk = 0, lrclk = 0, din = 0;
    reg [31:0] left_word = 32'h12350000, right_word = 0;
    wire signed [31:0] left_sample, right_sample;
    wire left_valid, right_valid, lrclk_edge;
    tri1 scl, sda;

    i2s receiver (
        .clk(clk), .rst(rst), .bclk(bclk), .lrclk(lrclk), .din(din),
        .out_left(left_sample), .out_right(right_sample), .input_active(),
        .left_valid(left_valid), .right_valid(right_valid),
        .left_ready(1'b1), .right_ready(1'b1), .clean_bclk(), .clean_lrclk(),
        .bclk_neg_edge(), .bclk_pos_edge(), .lrclk_neg_edge(),
        .lrclk_pos_edge(lrclk_edge)
    );

    registers #(.SCLK_HZ_NOM(4000), .SCLK_HZ_48(4000)) dut (
        .mclk(mclk), .rst(rst), .sclk(clk), .prst(rst), .family_sclk(1'b0),
        .lrclk_pos_edge(lrclk_edge), .input_left(left_sample), .input_right(right_sample),
        .input_left_valid(left_valid), .input_right_valid(right_valid),
        .rate_locked(1'b1), .rate_code(2'd1), .asrc_enable(1'b0),
        .asrc_samp_avail_l(16'd0), .asrc_samp_avail_r(16'd0),
        .dither_en(1'b0), .mode(2'd0), .bypass_interp_ctrl(1'b0),
        .output_mute_ctrl(1'b0), .input_mute_ctrl(1'b0),
        .input_atten_ctrl(2'd0), .rz_ctrl(1'b0), .servo_error(16'sd0),
        .servo_step_adj(32'sd0), .servo_fifo_count(16'd0),
        .i2c_scl(scl), .i2c_sda(sda), .i2c_reg3_wr(), .i2c_reg3_wdata(),
        .volume_target(), .volume_update_toggle()
    );

    integer channel, bit_pos;
    reg [31:0] word_now, previous_word = 0;
    initial begin
        forever begin
            for (channel = 0; channel < 2; channel = channel + 1) begin
                word_now = channel == 0 ? left_word : right_word;
                for (bit_pos = 0; bit_pos < 32; bit_pos = bit_pos + 1) begin
                    bclk = 0;
                    lrclk = channel;
                    din = bit_pos == 0 ? previous_word[0] : word_now[32-bit_pos];
                    #60; bclk = 1; #60;
                end
                previous_word = word_now;
            end
        end
    end

    task check_depth(input [31:0] left, input [31:0] right, input [5:0] expected);
        begin
            left_word = left;
            right_word = right;
            repeat (9000) @(posedge clk);
            #1;
            if (dut.input_bits_mclk !== expected)
                $fatal(1, "I2S depth expected %0d, got %0d", expected, dut.input_bits_mclk);
        end
    endtask

    initial begin
        repeat (8) @(negedge clk);
        rst = 0;
        check_depth(32'h12350000, 32'd0, 16);
        check_depth(32'd0, 32'h12345700, 24);
        check_depth(32'h1234567b, 32'd0, 32);
        check_depth(32'd0, 32'd0, 0);
        $display("PASS: serial I2S 16, 24, 32 and silence through receiver");
        $finish;
    end
endmodule

`default_nettype wire
