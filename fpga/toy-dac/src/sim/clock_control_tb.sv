`timescale 1ns / 1ps
module clock_control_tb;
    reg clk = 0;
    reg osc44 = 0;
    reg osc48 = 0;
    always #41.666667 clk = ~clk;
    always #22.144274 osc44 = ~osc44;
    always #20.345052 osc48 = ~osc48;
    wire en44, en48;
    wire [3:0] led;
    tri1 scl, sda;

    top dut (
        .clk(clk), .ext_clk1(osc44 & en44), .ext_clk2(osc48 & en48),
        .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .bclk(1'b0), .lrclk(1'b0), .din(1'b0), .bypass(1'b0),
        .btn(2'b00), .led(led), .i2c_scl(scl), .i2c_sda(sda)
    );

    task press_button;
        begin
            @(negedge dut.mclk);
            force dut.btn1_db = 1'b1;
            repeat (4) @(negedge dut.mclk);
            force dut.btn1_db = 1'b0;
            repeat (4) @(negedge dut.mclk);
        end
    endtask

    task check_state(input expected_family, input expected_dither);
        begin
            if ({en48, en44} !== (expected_family ? 2'b10 : 2'b01) ||
                dut.clk_sel !== expected_family || dut.prst !== 1'b0)
                $fatal(1, "Clock selection or reset mismatch");
            if (dut.dither_en !== expected_dither ||
                led[3] !== expected_dither || led[1:0] !== 2'b00)
                $fatal(1, "Dither control/LED or mode mismatch");
            if (dut.debug2 !== 1'b0)
                $fatal(1, "Debug clock output must remain disabled");
        end
    endtask

    initial begin
        #100_000;
        check_state(1'b0, 1'b1);
        press_button;
        check_state(1'b0, 1'b0);
        press_button;
        check_state(1'b0, 1'b1);
        // Isolate bridge behavior from the rate detector's debounce interval.
        force dut.rm_rate_code = 2'd2;
        #2_000_000;
        check_state(1'b1, 1'b1);
        press_button;
        check_state(1'b1, 1'b0);
        force dut.rm_rate_code = 2'd1;
        #2_000_000;
        check_state(1'b0, 1'b0);
        release dut.rm_rate_code;
        $display("PASS clock_control_tb: dither, LEDs, automatic family selection");
        $finish;
    end
    initial begin
        #6_000_000;
        $fatal(1, "Simulation timeout");
    end
endmodule
