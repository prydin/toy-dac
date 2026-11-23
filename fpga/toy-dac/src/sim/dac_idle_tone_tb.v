`timescale 1ns / 1ps
`default_nettype none

// Hardware-matched dither sweep. Each dump contains one byte (0/1) per
// modulator update, NOT per fabric clock. See README for analysis commands.
module dac_idle_tone_tb #(
    parameter integer SAMPLES_PER_RUN = 4_194_304,
    parameter integer SETTLE_CYCLES = 100_000,
    parameter integer SCLK_HZ = 24_576_000,
    parameter integer RATE_DIV = 2,
    parameter integer MAX_VARIANT = 2
);
    `include "dsm_coeffs.vh"

    localparam real T_CLK_NS = 1.0e9 / SCLK_HZ;
    reg clk = 1'b0;
    always #(T_CLK_NS / 2.0) clk = ~clk;
    reg rst = 1'b1;
    reg signed [31:0] din = 0;
    wire [31:0] random1, random2;
    integer dc_level = 0;
    integer sine_mode = 0;
    integer sample_index = 0;
    integer done_count = 0;
    integer failed_count = 0;
    string label_name;

    random #(
        .SEED1(64'hcafebabe01234567),
        .SEED2(64'hdeadbeef89abcdef)
    ) rng_left (.clk(clk), .rst(rst), .dout(random1));
    random #(
        .SEED1(64'h0f1e2d3c4b5a6978),
        .SEED2(64'h87654321fedcba98)
    ) rng_right (.clk(clk), .rst(rst), .dout(random2));

    // Use the same seeds, reset phase and PRNG cadence as root.v.
    // Update the optional stimulus on a falling edge to avoid DUT races.
    always @(negedge clk) begin
        if (!rst) begin
            sample_index = sample_index + 1;
            if (sine_mode)
                din = $rtoi(0.9 * 2147483647.0 *
                    $sin(6.283185307179586 * 1000.0 * sample_index / SCLK_HZ));
            else
                din = dc_level;
        end
    end

    initial begin
        if (SAMPLES_PER_RUN < 1 || SETTLE_CYCLES < 1 || RATE_DIV < 1 ||
            MAX_VARIANT < 0 || MAX_VARIANT > 2)
            $fatal(1, "Invalid run length or divider");
        if (!$value$plusargs("dc=%d", dc_level)) dc_level = 0;
        if (!$value$plusargs("sine=%d", sine_mode)) sine_mode = 0;
        if (!$value$plusargs("label=%s", label_name)) label_name = "zero";
        $display("ORDER=%0d SCLK=%0d RATE_DIV=%0d dump_rate=%f Hz",
                 DSM_ORDER, SCLK_HZ, RATE_DIV, 1.0 * SCLK_HZ / RATE_DIV);
        repeat (8) @(negedge clk);
        rst = 1'b0;
        wait (done_count == MAX_VARIANT + 1);
        if (failed_count != 0)
            $fatal(1, "%0d dither settings overflowed; their dumps are empty", failed_count);
        $display("PASS: all dither settings completed without state overflow");
        $finish;
    end

    genvar variant;
    generate for (variant = 0; variant <= MAX_VARIANT; variant = variant + 1) begin : sweep
        // Dither experiments stay in the bench, not in production dac.v.
        // 0=off, 1=half, 2=baseline.
        wire [31:0] noise1 = (variant == 0) ? 32'd0 :
                            (variant == 1) ? {random1[31], random1[31:1]} : random1;
        wire [31:0] noise2 = (variant == 0) ? 32'd0 :
                            (variant == 1) ? {random2[31], random2[31:1]} : random2;
        wire dout;
        dac #(
            .ORDER(DSM_ORDER),
            .COEFF_W(DSM_COEFF_W),
            .COEFF_FRAC(DSM_COEFF_FRAC),
            .N_G(DSM_N_G),
            .RATE_DIV(RATE_DIV),
            .DSM_A(DSM_A),
            .DSM_C(DSM_C),
            .DSM_B1(DSM_B[0]),
            .DSM_G(DSM_G)
        ) dut (
            .clk(clk), .rst(rst), .din(din), .dvalid(1'b1),
            .dither1(noise1),
            .dither2(noise2),
            .dout(dout)
        );

        integer fd, count = 0, stage;
        bit failed = 0;
        longint signed expected, state_limit;
        real peak_state = 0.0, magnitude;
        string filename;
        initial begin
            wait (!rst);
            filename = $sformatf("%s_%s_v%0d.bin",
                                sine_mode ? "sine" : "idle", label_name, variant);
            fd = $fopen(filename, "wb");
            if (fd == 0) $fatal(1, "Cannot open %s", filename);
            state_limit = 64'sd1 <<< (dut.STATE_W - 1);
            begin : capture
            while (count < SETTLE_CYCLES + SAMPLES_PER_RUN) begin
                @(posedge clk);
                if (!rst && dut.mod_en) begin
                    if (variant == 2 &&
                        (dut.dither_a !== $signed({{2{dut.dither1_held[31]}}, dut.dither1_held[31:2]}) ||
                         dut.dither_b !== $signed({{2{dut.dither2_held[31]}}, dut.dither2_held[31:2]})))
                        $fatal(1, "Default dither differs from legacy arithmetic");
                    for (stage = 0; stage < DSM_ORDER; stage = stage + 1) begin
                        expected = $signed(dut.sigma[stage]);
                        if (stage == 0)
                            expected = expected + $signed(dut.mul_q(dut.din_q, DSM_B[0]));
                        else
                            expected = expected + $signed(dut.mul_q(dut.sigma[stage-1], DSM_C[stage-1]));
                        expected = expected - $signed(dut.mul_q(dut.v_full, DSM_A[stage]));
                        for (integer pair_idx = 0; pair_idx < DSM_N_G; pair_idx = pair_idx + 1)
                            if (stage == DSM_ORDER - 2 - 2 * pair_idx)
                                expected = expected - $signed(dut.mul_q(
                                    dut.sigma[stage+1], DSM_G[pair_idx]));
                        if (expected >= state_limit || expected < -state_limit) begin
                            $display("FAIL: state overflow: variant=%0d stage=%0d sample=%0d",
                                     variant, stage, count);
                            failed = 1;
                            disable capture;
                        end
                        magnitude = expected;
                        if (magnitude < 0.0) magnitude = -magnitude;
                        if (magnitude > peak_state) peak_state = magnitude;
                    end
                    #1;
                    if ($isunknown(dout)) $fatal(1, "Unknown output: variant=%0d", variant);
                    if (count >= SETTLE_CYCLES)
                        $fwrite(fd, "%c", {7'b0, dout});
                    count = count + 1;
                end
            end
            end
            $fclose(fd);
            if (failed) begin
                // Invalidate partial captures so analysis cannot mistake them
                // for a valid stable-loop spectrum.
                fd = $fopen(filename, "wb");
                if (fd == 0) $fatal(1, "Cannot invalidate %s", filename);
                $fclose(fd);
                failed_count = failed_count + 1;
            end else
                $display("%s: samples=%0d peak_state=%f FS",
                         filename, SAMPLES_PER_RUN, peak_state / 2147483648.0);
            done_count = done_count + 1;
        end
    end endgenerate
endmodule

`default_nettype wire
