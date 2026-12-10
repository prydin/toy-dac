`timescale 1ns / 1ps
`default_nettype none

module input_rate_tb;
    reg mclk = 0, sclk = 0;
    always #5 mclk = ~mclk;
    always #7 sclk = ~sclk;
    reg rst = 1, prst = 1, family = 0, edges_enabled = 1, edge_override = 0;
    reg [31:0] left_data = 0, right_data = 0;
    reg left_valid = 0, right_valid = 0;
    reg [1:0] divider = 0;
    wire lrclk_edge = edge_override || (edges_enabled && divider == 0);
    always @(negedge sclk) divider <= divider + 1'b1;

    tri1 scl, sda;
    reg scl_low = 0, sda_low = 0;
    assign scl = scl_low ? 1'b0 : 1'bz;
    assign sda = sda_low ? 1'b0 : 1'bz;

    registers #(.SCLK_HZ_NOM(1000), .SCLK_HZ_48(1200)) dut (
        .mclk(mclk), .rst(rst), .sclk(sclk), .prst(prst),
        .family_sclk(family), .lrclk_pos_edge(lrclk_edge),
        .input_left(left_data), .input_right(right_data),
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

    registers production_windows (
        .mclk(mclk), .rst(rst), .sclk(sclk), .prst(prst),
        .family_sclk(family), .lrclk_pos_edge(lrclk_edge),
        .input_left(left_data), .input_right(right_data),
        .input_left_valid(left_valid), .input_right_valid(right_valid),
        .rate_locked(1'b0), .rate_code(2'd0), .asrc_enable(1'b0),
        .asrc_samp_avail_l(16'd0), .asrc_samp_avail_r(16'd0),
        .dither_en(1'b0), .mode(2'd0), .bypass_interp_ctrl(1'b0),
        .output_mute_ctrl(1'b0), .input_mute_ctrl(1'b0),
        .input_atten_ctrl(2'd0), .rz_ctrl(1'b0), .servo_error(16'sd0),
        .servo_step_adj(32'sd0), .servo_fifo_count(16'd0),
        .i2c_scl(), .i2c_sda(), .i2c_reg3_wr(), .i2c_reg3_wdata(),
        .volume_target(), .volume_update_toggle()
    );

    task start_bus;
        begin
            sda_low = 0; scl_low = 0; #100;
            sda_low = 1; #100; scl_low = 1; #100;
        end
    endtask

    task stop_bus;
        begin
            scl_low = 1; sda_low = 1; #100;
            scl_low = 0; #100; sda_low = 0; #100;
        end
    endtask

    task send_byte(input [7:0] value);
        integer i;
        begin
            for (i = 7; i >= 0; i = i - 1) begin
                scl_low = 1; sda_low = ~value[i]; #100;
                scl_low = 0; #100; scl_low = 1; #100;
            end
            sda_low = 0; #100;
            scl_low = 0; #100;
            if (sda !== 1'b0) $fatal(1, "I2C NACK for %h", value);
            scl_low = 1; #100;
        end
    endtask

    task read_register(input [7:0] addr, output [7:0] value);
        integer i;
        begin
            start_bus;
            send_byte(8'hc0);
            send_byte(addr);
            start_bus;
            send_byte(8'hc1);
            for (i = 7; i >= 0; i = i - 1) begin
                sda_low = 0; #100;
                scl_low = 0; #100; value[i] = sda;
                scl_low = 1; #100;
            end
            sda_low = 0; #100; scl_low = 0; #100; scl_low = 1; #100;
            stop_bus;
        end
    endtask

    task reject_write(input [7:0] addr);
        integer i;
        begin
            start_bus;
            send_byte(8'hc0);
            send_byte(addr);
            for (i = 7; i >= 0; i = i - 1) begin
                scl_low = 1; sda_low = 1; #100;
                scl_low = 0; #100; scl_low = 1; #100;
            end
            sda_low = 0; #100; scl_low = 0; #100;
            if (sda !== 1'b1) $fatal(1, "Read-only register accepted a write");
            scl_low = 1; #100;
            stop_bus;
        end
    endtask

    task wait_for_rate(input [31:0] expected);
        integer i;
        begin
            for (i = 0; i < 40000 && dut.input_rate_mclk !== expected; i = i + 1)
                @(posedge mclk);
            if (dut.input_rate_mclk !== expected)
                $fatal(1, "Expected rate %0d, got %0d", expected, dut.input_rate_mclk);
        end
    endtask

    task check_bits(input [31:0] left_word, input [31:0] right_word,
                    input left_en, input right_en, input [7:0] expected);
        reg [7:0] value;
        begin
            @(negedge sclk);
            left_data = left_word; right_data = right_word;
            left_valid = left_en; right_valid = right_en;
            repeat (2200) @(negedge sclk);
            read_register(8'h11, value);
            if (value !== expected)
                $fatal(1, "Input depth expected %0d got %0d", expected, value);
        end
    endtask

    reg [7:0] lo, b1, b2, b3, ctrl;
    reg [31:0] edges_before_boundary;
    initial begin
        repeat (5) @(negedge mclk);
        rst = 0;
        @(negedge sclk); prst = 0;
        #1;
        if (production_windows.rate_window_limit !== 25'd22579199)
            $fatal(1, "44.1 kHz window is not 22579200 clocks");
        while (dut.rate_window != 999) @(negedge sclk);
        edges_before_boundary = dut.rate_edges;
        edge_override = 1'b1;
        @(posedge sclk); #1;
        if (dut.rate_mailbox !== edges_before_boundary + 1 ||
            dut.rate_window !== 0 || dut.rate_edges !== 0)
            $fatal(1, "Last-cycle LRCLK edge was not included in the window");
        edge_override = 1'b0;
        wait_for_rate(250);
        read_register(8'h0d, lo);
        read_register(8'h0e, b1);
        read_register(8'h0f, b2);
        read_register(8'h10, b3);
        if ({b3, b2, b1, lo} !== 32'd250)
            $fatal(1, "44.1-family register read incorrect");
        read_register(8'h03, ctrl);
        if (ctrl !== 8'd0) $fatal(1, "Existing control register changed");
        reject_write(8'h0d);

        @(negedge sclk); prst = 1; family = 1;
        repeat (5) @(negedge sclk);
        if (dut.input_rate_mclk !== 0) $fatal(1, "Rate not cleared on clock switch");
        prst = 0;
        #1;
        if (production_windows.rate_window_limit !== 25'd24575999)
            $fatal(1, "48 kHz window is not 24576000 clocks");
        wait_for_rate(300);
        read_register(8'h0d, lo);
        @(negedge sclk); edges_enabled = 0;
        wait_for_rate(0);
        read_register(8'h0e, b1);
        read_register(8'h0f, b2);
        read_register(8'h10, b3);
        if ({b3, b2, b1, lo} !== 32'd300)
            $fatal(1, "I2C snapshot torn after update: %h snapshot=%h",
                   {b3, b2, b1, lo}, dut.i2c_inst.input_rate_snapshot);
        read_register(8'h0d, lo);
        read_register(8'h0e, b1);
        if ({b1, lo} !== 16'd0) $fatal(1, "Missing LRCLK did not read as zero");
        check_bits(32'h12350000, 32'h00000000, 1, 0, 16);
        check_bits(32'h80000000, 32'h00000100, 1, 1, 24);
        check_bits(32'h80000000, 32'h00000002, 0, 1, 32);
        check_bits(32'hffffffff, 32'hffffffff, 0, 0, 0);
        check_bits(32'h00000000, 32'h00000000, 1, 1, 0);
        check_bits(32'h00000001, 32'h00000000, 1, 0, 0);
        @(negedge sclk);
        left_valid = 0;
        while (dut.rate_window != 1199) @(negedge sclk);
        right_data = 32'h00000100;
        right_valid = 1;
        @(posedge sclk); #1;
        if (dut.input_bits_mailbox !== 24)
            $fatal(1, "Boundary sample omitted from bit-depth measurement");
        @(negedge sclk);
        right_valid = 0;
        repeat (1300) @(negedge sclk);
        if (dut.input_bits_mailbox !== 0)
            $fatal(1, "Bit-depth measurement did not clear for the next window");
        reject_write(8'h11);
        $display("PASS: rate, bit depth, I2C, reset and window boundaries");
        $finish;
    end
endmodule

`default_nettype wire
