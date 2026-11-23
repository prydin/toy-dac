`timescale 1ns / 1ps
module switching_test_tb;
    reg clk = 0;
    always #20.345052 clk = ~clk;
    wire en44, en48, l, ln, r, rn;
    switching_test dut (
        .ext_clk2(clk), .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .dac_out_l(l), .dac_out_ln(ln), .dac_out_r(r), .dac_out_rn(rn)
    );
    integer cycle, ones = 0, edges = 0;
    reg previous = 0;
    initial begin
        for (cycle = 0; cycle < 10000; cycle = cycle + 1) begin
            @(posedge clk);
            #1;
            if ({en44, en48} !== 2'b01)
                $fatal(1, "Wrong oscillator enables");
            if (l !== ((cycle / 4) % 2) || r !== l || ln !== ~l || rn !== ~r)
                $fatal(1, "Unexpected output at cycle %0d", cycle);
            ones = ones + l;
            if (l != previous) edges = edges + 1;
            previous = l;
        end
        if (ones != 5000 || edges != 2499)
            $fatal(1, "Wrong duty cycle or divide ratio");
        $display("PASS: 24.576 MHz / 8 = 3.072 MHz, 50%% duty, complementary stereo, constant enables");
        $finish;
    end
endmodule
