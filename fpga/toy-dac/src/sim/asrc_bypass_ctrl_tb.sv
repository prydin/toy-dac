`timescale 1ns / 1ps

module asrc_bypass_ctrl_tb;
    reg clk = 0, osc44 = 0, osc48 = 0;
    always #41.666667 clk = ~clk;
    always #22.144274 osc44 = ~osc44;
    always #20.345052 osc48 = ~osc48;
    wire en44, en48;
    tri1 scl, sda;
    reg scl_low = 0, sda_low = 0;
    assign scl = scl_low ? 1'b0 : 1'bz;
    assign sda = sda_low ? 1'b0 : 1'bz;

    top dut (
        .clk(clk), .ext_clk1(osc44 & en44), .ext_clk2(osc48 & en48),
        .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .bclk(1'b0), .lrclk(1'b0), .din(1'b0),
        .btn(2'b00), .i2c_scl(scl), .i2c_sda(sda)
    );

    task start_bus;
        begin
            sda_low = 0; scl_low = 0; #500;
            sda_low = 1; #500; scl_low = 1; #500;
        end
    endtask

    task stop_bus;
        begin
            scl_low = 1; sda_low = 1; #500;
            scl_low = 0; #500; sda_low = 0; #500;
        end
    endtask

    task send_byte(input [7:0] value);
        integer bit_index;
        begin
            for (bit_index = 7; bit_index >= 0; bit_index = bit_index - 1) begin
                scl_low = 1; sda_low = ~value[bit_index]; #500;
                scl_low = 0; #500; scl_low = 1; #500;
            end
            sda_low = 0; #500;
            scl_low = 0; #500;
            if (sda !== 1'b0) $fatal(1, "I2C NACK for byte %h", value);
            scl_low = 1; #500;
        end
    endtask

    task write_ctrl(input [7:0] value);
        begin
            start_bus;
            send_byte(8'ha0);
            send_byte(8'h03);
            send_byte(value);
            stop_bus;
            #1000;
        end
    endtask

    task read_ctrl(output [7:0] value);
        integer bit_index;
        begin
            start_bus;
            send_byte(8'ha0);
            send_byte(8'h03);
            start_bus;
            send_byte(8'ha1);
            for (bit_index = 7; bit_index >= 0; bit_index = bit_index - 1) begin
                sda_low = 0; #500;
                scl_low = 0; #500; value[bit_index] = sda;
                scl_low = 1; #500;
            end
            sda_low = 0; #500; scl_low = 0; #500; scl_low = 1; #500;
            stop_bus;
        end
    endtask

    reg [7:0] control;
    initial begin
        #100_000;
        force dut.i2s_left = 32'sd123;
        force dut.i2s_right = -32'sd456;
        force dut.left_valid = 1'b1;
        force dut.right_valid = 1'b0;
        force dut.dac_in_left_paced = 32'sd789;
        force dut.dac_in_right_paced = -32'sd987;
        force dut.dac_dv_left = 1'b0;
        force dut.dac_dv_right = 1'b1;
        force dut.i2s_clock_alive = 1'b1;
        force dut.rm_mute_sclk = 1'b1;
        read_ctrl(control);
        if (control !== 8'h01 || dut.bypass_active !== 1'b0 ||
            dut.dac_din_left !== 32'sd789 || dut.dac_din_right !== -32'sd987 ||
            dut.dac_dvalid_l !== 1'b0 || dut.dac_dvalid_r !== 1'b1 || dut.audio_mute !== 1'b1)
            $fatal(1, "Default ASRC path or control readback incorrect: %h", control);

        write_ctrl(8'h05);
        read_ctrl(control);
        if (control !== 8'h05 || dut.bypass_active !== 1'b1 ||
            dut.dac_din_left !== 32'sd123 || dut.dac_din_right !== -32'sd456 ||
            dut.dac_dvalid_l !== 1'b1 || dut.dac_dvalid_r !== 1'b0 || dut.audio_mute !== 1'b0)
            $fatal(1, "I2S bypass path or control readback incorrect: %h", control);

        write_ctrl(8'h15);
        if (dut.dac_din_left !== 32'd0 || dut.dac_din_right !== 32'd0)
            $fatal(1, "Input mute does not apply to bypass");

        write_ctrl(8'h07);
        if (dut.mode_sclk !== 2'd1 || dut.bypass_active !== 1'b0 ||
            dut.dac_din_left !== dut.dds_data || dut.dac_din_right !== dut.dds_data)
            $fatal(1, "Bypass affected direct DDS mode");

        write_ctrl(8'h01);
        read_ctrl(control);
        if (control !== 8'h01 || dut.bypass_active !== 1'b0 ||
            dut.dac_din_left !== 32'sd789 || dut.dac_din_right !== -32'sd987 ||
            dut.audio_mute !== 1'b1)
            $fatal(1, "ASRC path not restored: %h", control);

        $display("PASS asrc_bypass_ctrl_tb: I2C control, readback and datapath");
        $finish;
    end
    initial begin
        #2_000_000;
        $fatal(1, "Simulation timeout");
    end
endmodule
