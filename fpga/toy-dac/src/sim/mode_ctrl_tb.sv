`timescale 1ns / 1ps

// M2/M3 check: mode crosses to sclk without passing through other
// values, and a control write with bit 1 equal to its readback keeps
// the button-selected DC/OFF modes.

module mode_ctrl_tb;
    reg clk = 0, osc44 = 0, osc48 = 0;
    always #41.666667 clk = ~clk;
    always #22.144274 osc44 = ~osc44;
    always #20.345052 osc48 = ~osc48;
    wire en44, en48;
    reg [1:0] btn = 0;
    tri1 scl, sda;
    reg scl_low = 0, sda_low = 0;
    assign scl = scl_low ? 1'b0 : 1'bz;
    assign sda = sda_low ? 1'b0 : 1'bz;

    top dut (
        .clk(clk), .ext_clk1(osc44 & en44), .ext_clk2(osc48 & en48),
        .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .bclk(1'b0), .lrclk(1'b0), .din(1'b0),
        .btn(btn), .i2c_scl(scl), .i2c_sda(sda)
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
            send_byte(8'hc0);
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
            send_byte(8'hc0);
            send_byte(8'h03);
            start_bus;
            send_byte(8'hc1);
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
    reg [1:0] last = 0;
    integer changes = 0;
    always @(posedge dut.sclk) if (dut.mode_sclk !== last) begin
        $display("%0t mode_sclk %0d -> %0d (mode=%0d)", $time, last, dut.mode_sclk, dut.mode);
        if (dut.mode_sclk !== dut.mode) $fatal(1, "mode_sclk took a value mode does not have");
        last = dut.mode_sclk; changes = changes + 1;
    end
    task expect_mode(input [1:0] m, input [7:0] ctl);
        begin
            #5000; read_ctrl(control);
            if (dut.mode !== m || dut.mode_sclk !== m || control[1] !== (m == 2'd1))
                $fatal(1, "expected mode %0d got %0d/%0d ctrl %h", m, dut.mode, dut.mode_sclk, control);
        end
    endtask
    task press;
        begin btn[0] = 1; #25_000_000; btn[0] = 0; #25_000_000; end
    endtask
    initial begin
        #100_000;
        expect_mode(0, 0);
        write_ctrl(8'h03); expect_mode(1, 0);          // I2S -> DDS
        press;            expect_mode(2, 0);           // button: DDS -> DC
        write_ctrl(8'h00); expect_mode(2, 0);          // RMW-style write keeps DC
        press;            expect_mode(3, 0);           // DC -> OFF
        write_ctrl(8'h01); expect_mode(3, 0);          // keeps OFF
        write_ctrl(8'h03); expect_mode(1, 0);          // explicit DDS
        write_ctrl(8'h01); expect_mode(0, 0);          // DDS -> I2S
        $display("PASS mode_ctrl_tb: %0d mode changes, all clean", changes);
        $finish;
    end
endmodule
