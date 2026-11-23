`timescale 1ns / 1ps
// Checks the CTRL bit 7 return-to-zero output coding on the real top-level
// pins: NRZ is unchanged, RZ alternates one active sclk (P=bit, N=~bit) with
// one all-low sclk, the active cycle shows the current modulator bit, and the
// mute path still forces all pins low.
module rz_output_tb;
    reg clk = 0;
    reg osc44 = 0;
    reg osc48 = 0;
    always #41.666667 clk = ~clk;
    always #22.144274 osc44 = ~osc44;
    always #20.345052 osc48 = ~osc48;
    wire en44, en48;
    wire [3:0] led;
    wire l, ln, r, rn;
    tri1 scl, sda;

    top dut (
        .clk(clk), .ext_clk1(osc44 & en44), .ext_clk2(osc48 & en48),
        .ext_clk1_enable(en44), .ext_clk2_enable(en48),
        .dac_out_l(l), .dac_out_ln(ln), .dac_out_r(r), .dac_out_rn(rn),
        .bclk(1'b0), .lrclk(1'b0), .din(1'b0), .bypass(1'b0),
        .btn(2'b00), .led(led), .i2c_scl(scl), .i2c_sda(sda)
    );

    integer errors = 0;

    task automatic check_nrz(input integer cycles);
        integer n, ones, edges_l, run;
        reg prev_l;
        begin
            ones = 0; edges_l = 0; run = 0;
            @(negedge dut.sclk) prev_l = l;
            for (n = 0; n < cycles; n = n + 1) begin
                @(negedge dut.sclk);
                if (ln !== ~l || rn !== ~r) begin
                    errors = errors + 1;
                    if (errors < 10) $display("NRZ leg mismatch at %t", $time);
                end
                if (l !== prev_l) begin
                    edges_l = edges_l + 1;
                    if (edges_l > 1 && run % 2 != 1) begin
                        errors = errors + 1;
                        if (errors < 10) $display("NRZ odd-length bit at %t", $time);
                    end
                    run = 0;
                end else begin
                    run = run + 1;
                end
                ones = ones + l;
                prev_l = l;
            end
            if (ones == 0 || ones == cycles || edges_l == 0)
                $fatal(1, "NRZ stream is static (ones=%0d edges=%0d mode_sclk=%0d mute=%b omute=%b prst=%b raw=%b)",
                       ones, edges_l, dut.mode_sclk, dut.audio_mute, dut.output_mute_sclk, dut.prst, dut.dac_raw_l);
            $display("NRZ: %0d cycles, %0d ones, %0d left edges", cycles, ones, edges_l);
        end
    endtask

    task automatic check_rz(input integer cycles);
        integer n, active_l, ones_l, edges_total;
        reg prev_active, first;
        reg [3:0] prev_pins;
        begin
            active_l = 0; ones_l = 0; edges_total = 0; first = 1;
            for (n = 0; n < cycles; n = n + 1) begin
                @(negedge dut.sclk);
                if ((l & ln) || (r & rn)) begin
                    errors = errors + 1;
                    if (errors < 10) $display("RZ both legs high at %t", $time);
                end
                if ((l | ln) !== (r | rn)) begin
                    errors = errors + 1;
                    if (errors < 10) $display("RZ L/R phase mismatch at %t", $time);
                end
                if (!first && (l | ln) === prev_active) begin
                    errors = errors + 1;
                    if (errors < 10) $display("RZ phase did not alternate at %t", $time);
                end
                // Active cycle must show the bit currently held by the modulator;
                // a one-cycle misalignment would show the previous/next bit.
                if ((l | ln) && (l !== dut.dac_raw_l || r !== dut.dac_raw_r)) begin
                    errors = errors + 1;
                    if (errors < 10) $display("RZ active bit misaligned at %t", $time);
                end
                if (!first)
                    edges_total = edges_total + $countones({l, ln, r, rn} ^ prev_pins);
                active_l = active_l + (l | ln);
                ones_l = ones_l + l;
                prev_active = l | ln;
                prev_pins = {l, ln, r, rn};
                first = 0;
            end
            if (ones_l == 0 || ones_l == active_l)
                $fatal(1, "RZ stream is static; test is not exercising the modulator");
            // Every sclk exactly one leg per channel toggles (pulse rise or fall).
            if (edges_total != 2 * (cycles - 1))
                $fatal(1, "RZ edge count %0d, expected %0d", edges_total, 2 * (cycles - 1));
            $display("RZ: %0d cycles, %0d active, %0d left ones, %0d edges", cycles, active_l, ones_l, edges_total);
        end
    endtask

    initial begin
        force dut.mode = 2'd1;      // DDS test tone; no I2S needed, no audio_mute
        #200_000;
        if (dut.prst !== 1'b0) $fatal(1, "pipeline still in reset");
        if (dut.registers_inst.i2c_reg3_rdata[7] !== 1'b0) $fatal(1, "RZ readback not 0 by default");

        check_nrz(4000);

        force dut.rz_ctrl = 1'b1;
        repeat (4) @(negedge dut.sclk);
        if (dut.registers_inst.i2c_reg3_rdata[7] !== 1'b1) $fatal(1, "RZ readback not 1");
        check_rz(4000);

        force dut.output_mute_ctrl = 1'b1;
        repeat (4) @(negedge dut.sclk);
        repeat (200) begin
            @(negedge dut.sclk);
            if ({l, ln, r, rn} !== 4'b0) $fatal(1, "Mute did not force pins low in RZ mode");
        end
        force dut.output_mute_ctrl = 1'b0;

        force dut.rz_ctrl = 1'b0;
        repeat (8) @(negedge dut.sclk);
        check_nrz(2000);

        if (errors != 0) $fatal(1, "FAIL rz_output_tb: %0d errors", errors);
        $display("PASS rz_output_tb: NRZ unchanged, RZ alternates and is aligned, mute works");
        $finish;
    end
    initial begin
        #2_000_000;
        $fatal(1, "Simulation timeout");
    end
endmodule
