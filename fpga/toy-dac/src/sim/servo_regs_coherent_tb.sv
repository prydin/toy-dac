`timescale 1ns / 1ps
`default_nettype none

// Checks that multi-byte servo diagnostics read over I2C are coherent.
// The sclk side changes every cycle and packs each value so that its upper
// half is the bitwise inverse of its lower half. A read assembled from bytes
// of two different samples breaks that relation. Reading the low byte first
// must latch the rest (see i2c_slave.v), and the sclk->mclk mailbox in
// registers.v must deliver all bits from the same sclk cycle.
module servo_regs_coherent_tb;
    reg mclk = 0, sclk = 0;
    always #9.26 mclk = ~mclk;      // ~54 MHz
    always #22.14 sclk = ~sclk;     // ~22.58 MHz, unrelated to mclk
    reg rst = 1, prst = 1;
    reg [15:0] cnt = 0;
    always @(posedge sclk) cnt <= cnt + 16'd1;

    wire [31:0] step  = {cnt, ~cnt};
    wire [15:0] err   = {cnt[7:0], ~cnt[7:0]};
    wire [15:0] count = {cnt[10:3], ~cnt[10:3]};

    tri1 scl, sda;
    reg scl_low = 0, sda_low = 0;
    assign scl = scl_low ? 1'b0 : 1'bz;
    assign sda = sda_low ? 1'b0 : 1'bz;

    registers dut (
        .mclk(mclk), .rst(rst), .sclk(sclk), .prst(prst),
        .family_sclk(1'b0), .lrclk_pos_edge(1'b0),
        .input_left(32'd0), .input_right(32'd0),
        .input_left_valid(1'b0), .input_right_valid(1'b0),
        .rate_locked(1'b1), .rate_code(2'd1), .asrc_enable(1'b0),
        .asrc_samp_avail_l({8'd0, cnt[7:0]}), .asrc_samp_avail_r(16'd0),
        .dither_en(1'b0), .mode(2'd0), .bypass_interp_ctrl(1'b0),
        .output_mute_ctrl(1'b0), .input_mute_ctrl(1'b0),
        .input_atten_ctrl(2'd0), .rz_ctrl(1'b0), .servo_error(err),
        .servo_step_adj(step), .servo_fifo_count(count),
        .i2c_scl(scl), .i2c_sda(sda), .i2c_reg3_wr(), .i2c_reg3_wdata(),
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

    integer n, bad = 0;
    reg [7:0] b0, b1, b2, b3;
    reg [31:0] v;
    reg [7:0] last_full;
    initial begin
        #200 rst = 0; prst = 0;
        #2000;
        for (n = 0; n < 40; n = n + 1) begin
            read_register(8'h06, b0); read_register(8'h07, b1);
            read_register(8'h08, b2); read_register(8'h09, b3);
            v = {b3, b2, b1, b0};
            if (v[31:16] !== ~v[15:0]) begin
                bad = bad + 1; $display("FAIL step_adj %h", v);
            end
            read_register(8'h04, b0); read_register(8'h05, b1);
            if (b1 !== ~b0) begin
                bad = bad + 1; $display("FAIL servo_error %h%h", b1, b0);
            end
            read_register(8'h0A, b0); read_register(8'h0B, b1);
            if (b1 !== ~b0) begin
                bad = bad + 1; $display("FAIL fifo_count %h%h", b1, b0);
            end
        end
        // FIFO fullness must track the source and never be a torn value.
        for (n = 0; n < 20000; n = n + 1) begin
            @(posedge mclk);
            last_full = dut.fifo_fullness_mclk;
            #1;
            if (dut.fifo_fullness_mclk !== last_full &&
                dut.fifo_fullness_mclk - last_full > 8'd8) begin
                bad = bad + 1;
                $display("FAIL fullness jumped %h -> %h", last_full, dut.fifo_fullness_mclk);
            end
        end
        if (bad == 0) $display("PASS: servo diagnostics coherent over I2C");
        else $display("FAIL: %0d incoherent reads", bad);
        $finish;
    end
endmodule

`default_nettype wire
