`timescale 1ns / 1ps

module i2s_input_mute_tb;
    reg clk = 0;
    reg osc44 = 0;
    reg osc48 = 0;
    always #41.666667 clk = ~clk;
    always #22.144274 osc44 = ~osc44;
    always #20.345052 osc48 = ~osc48;
    wire en44, en48;
    tri1 scl, sda;
    reg signed [31:0] left_sample, right_sample;

    top dut (
        .clk(clk), .ext_clk1(osc44 & en44), .ext_clk2(osc48 & en48),
        .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .bclk(1'b0), .lrclk(1'b0), .din(1'b0),
        .btn(2'b00), .i2c_scl(scl), .i2c_sda(sda)
    );

    task check_samples(input signed [31:0] left, input signed [31:0] right);
        begin
            left_sample = left;
            right_sample = right;
            #1;
            if (dut.asrc_left_pre_atten !== left || dut.asrc_right_pre_atten !== right ||
                dut.dac_din_left !== left || dut.dac_din_right !== right)
                $fatal(1, "I2S input was changed: left=%0d right=%0d", left, right);
        end
    endtask

    initial begin
        force dut.i2s_left = left_sample;
        force dut.i2s_right = right_sample;
        force dut.mode_sclk = 2'd0;
        force dut.bypass_active = 1'b1;
        force dut.input_mute_sclk = 1'b0;

        check_samples(32'sd1, -32'sd1);
        check_samples(32'sd4095, -32'sd4095);
        check_samples(32'sd4096, -32'sd4096);
        check_samples(32'sh7fffffff, 32'sh80000000);

        force dut.input_mute_sclk = 1'b1;
        #1;
        if (dut.asrc_left_pre_atten !== 32'd0 || dut.asrc_right_pre_atten !== 32'd0 ||
            dut.dac_din_left !== 32'd0 || dut.dac_din_right !== 32'd0)
            $fatal(1, "Input mute did not zero both paths");

        force dut.mode_sclk = 2'd2;
        force dut.dds_data = 32'sd12345;
        #1;
        if (dut.asrc_left_pre_atten !== 32'sd12345 || dut.asrc_right_pre_atten !== 32'sd12345)
            $fatal(1, "Input mute affected the DDS-through-ASRC path");

        $display("PASS i2s_input_mute_tb: I2S samples pass through, mute is preserved");
        $finish;
    end
endmodule
