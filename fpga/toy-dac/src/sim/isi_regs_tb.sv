`timescale 1ns / 1ps
`default_nettype none

// Checks the ISI compensation registers 0x12..0x15: reset to zero, a
// low-byte write is staged and does not change the active value, the
// high-byte write commits both bytes at once with one toggle, L and R are
// independent, and reads return the active value. Also checks the TEST
// register 0x16 (per-channel silence bits).
module isi_regs_tb;
    reg mclk = 0, sclk = 0;
    always #9.26 mclk = ~mclk;      // ~54 MHz
    always #22.14 sclk = ~sclk;     // ~22.58 MHz, unrelated to mclk
    reg rst = 1, prst = 1;
    reg [15:0] cnt = 0;
    always @(posedge sclk) cnt <= cnt + 16'd1;

    wire [31:0] step  = {cnt, ~cnt};
    wire [15:0] err   = {cnt[7:0], ~cnt[7:0]};
    wire [15:0] count = {cnt[10:3], ~cnt[10:3]};

    wire signed [15:0] isi_l, isi_r;
    wire isi_tog;
    wire [1:0] sil;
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
        .volume_target(), .volume_update_toggle(),
        .isi_comp_l(isi_l), .isi_comp_r(isi_r), .isi_update_toggle(isi_tog),
        .chan_silence(sil)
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

    task write_register(input [7:0] addr, input [7:0] value);
        begin
            start_bus; send_byte(8'hc0); send_byte(addr); send_byte(value); stop_bus;
            #500;
        end
    endtask

    integer bad = 0;
    reg [7:0] b0, b1;
    reg tog0;
    initial begin
        #200 rst = 0; prst = 0;
        #2000;
        if (isi_l !== 16'sd0 || isi_r !== 16'sd0) begin bad = bad + 1; $display("FAIL reset values %h %h", isi_l, isi_r); end
        tog0 = isi_tog;
        write_register(8'h12, 8'h47);                 // stage L lo
        if (isi_l !== 16'sd0 || isi_tog !== tog0) begin bad = bad + 1; $display("FAIL lo write changed active value"); end
        write_register(8'h13, 8'hFC);                 // commit L = 0xFC47 (-953)
        if (isi_l !== -16'sd953 || isi_tog === tog0) begin bad = bad + 1; $display("FAIL L commit %h", isi_l); end
        if (isi_r !== 16'sd0) begin bad = bad + 1; $display("FAIL R changed by L write"); end
        write_register(8'h14, 8'h39); write_register(8'h15, 8'h03);   // R = 0x0339 (825)
        if (isi_r !== 16'sd825 || isi_l !== -16'sd953) begin bad = bad + 1; $display("FAIL R commit %h / L %h", isi_r, isi_l); end
        read_register(8'h12, b0); read_register(8'h13, b1);
        if ({b1, b0} !== 16'hFC47) begin bad = bad + 1; $display("FAIL L readback %h%h", b1, b0); end
        read_register(8'h14, b0); read_register(8'h15, b1);
        if ({b1, b0} !== 16'h0339) begin bad = bad + 1; $display("FAIL R readback %h%h", b1, b0); end
        write_register(8'h12, 8'h00); write_register(8'h13, 8'h00);
        if (isi_l !== 16'sd0) begin bad = bad + 1; $display("FAIL L back to zero"); end
        if (sil !== 2'b00) begin bad = bad + 1; $display("FAIL silence reset %b", sil); end
        write_register(8'h16, 8'h02);
        if (sil !== 2'b10) begin bad = bad + 1; $display("FAIL silence R %b", sil); end
        read_register(8'h16, b0);
        if (b0 !== 8'h02) begin bad = bad + 1; $display("FAIL TEST readback %h", b0); end
        write_register(8'h16, 8'h01);
        if (sil !== 2'b01) begin bad = bad + 1; $display("FAIL silence L %b", sil); end
        if (isi_l !== 16'sd0 || isi_r !== 16'sd825) begin bad = bad + 1; $display("FAIL TEST write touched ISI"); end
        if (bad == 0) $display("PASS: ISI compensation and TEST registers");
        else $display("FAIL: %0d errors", bad);
        $finish;
    end
endmodule

`default_nettype wire
