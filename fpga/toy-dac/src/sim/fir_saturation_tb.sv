`timescale 1ns / 1ps
`default_nettype none

// Instrument the real stereo ASRC/halfband cascade without modifying RTL.
// Each run starts with a fresh FIFO and uses an exact 1:8 input/output ratio.
module fir_saturation_tb;
    reg clk = 0;
    always #20.345 clk = ~clk;
    reg rst = 1;
    reg valid = 0;
    reg signed [31:0] left = 0, right = 0;
    wire signed [31:0] out_l, out_r;
    wire dv_l, dv_r;
    wire [15:0] avail_l, avail_r;
    reg measuring = 0;
    integer input_index = 0, cycle_index = 0;
    integer signal_kind = 0;
    real amplitude = 1.0, frequency = 1000.0, phase = 0.0;
    localparam real FS = 48000.0;
    localparam integer COEFF_W = 24;            // ASRC coefficient width
    localparam integer PROD_W  = COEFF_W + 32;  // ASRC product width

    asrc #(
        .WIDTH(32), .COEFF_W(COEFF_W), .PHASES(256), .TAPS(80),
        .COEFF_FILE("frac_asrc.mem"), .MCLK_HZ(24_576_000),
        .OUT_DIV(64), .SAMP_SETPOINT(89), .SERVO_ENABLE(0),
        .STEP_NOMINAL(32'h2000_0000)
    ) dut (
        .clk(clk), .rst(rst), .enable(1'b1), .step_nominal_in(32'h2000_0000),
        .i2s_left(left), .i2s_right(right), .left_valid(valid), .right_valid(valid),
        .dac_left(out_l), .dac_right(out_r), .dac_dv_left(dv_l), .dac_dv_right(dv_r),
        .dbg_samples_avail_l(avail_l), .dbg_samples_avail_r(avail_r),
        .in_consumed(), .dbg_step(), .dbg_servo_error(),
        .dbg_servo_step_adj(), .dbg_servo_fifo_count(), .adjust()
    );

    function automatic signed [31:0] sample_value(input real value);
        begin
            if (value >= 2147483647.0) sample_value = 32'sh7fffffff;
            else if (value <= -2147483648.0) sample_value = 32'sh80000000;
            else sample_value = $rtoi(value);
        end
    endfunction

    function automatic signed [31:0] clamp_value(input longint signed value);
        begin
            if (value > 64'sd2147483647) clamp_value = 32'sh7fffffff;
            else if (value < -64'sd2147483648) clamp_value = 32'sh80000000;
            else clamp_value = value[31:0];
        end
    endfunction

    always @(negedge clk) begin
        valid = 0;
        if (!rst) begin
            if (cycle_index == 0) begin
                valid = 1;
                case (signal_kind)
                    0: begin left = 32'sh7fffffff; right = 32'sh80000000; end
                    1: begin
                        if (input_index < 400) begin
                            left = sample_value(2147483647.0 * amplitude);
                            right = sample_value(-2147483648.0 * amplitude);
                        end else begin
                            left = sample_value(-2147483648.0 * amplitude);
                            right = sample_value(2147483647.0 * amplitude);
                        end
                    end
                    2: begin
                        left = sample_value(2147483647.0 * amplitude *
                            $sin(6.283185307179586 * frequency * input_index / FS + phase));
                        right = sample_value(2147483647.0 * amplitude *
                            $sin(6.283185307179586 * frequency * input_index / FS + phase + 1.5707963267948966));
                    end
                    3: begin
                        left = sample_value(2147483647.0 * amplitude *
                                            ((input_index % 4 < 2) ? 1.0 : -1.0));
                        right = sample_value(2147483647.0 * amplitude *
                                             (((input_index + 1) % 4 < 2) ? 1.0 : -1.0));
                    end
                endcase
                input_index = input_index + 1;
            end
            cycle_index = (cycle_index + 1) % 512;
        end
    end

    // Sample the value at the exact cycle in which each filter rounds/clamps.
    // The fractional accumulator addition is independently widened to detect wrap.
`define FRACTION_MON(NAME, ENGINE) \
    wire signed [59:0] NAME``_pre = ($signed(ENGINE.acc) + (60'sd1 <<< (COEFF_W-2))) >>> (COEFF_W-1); \
    wire signed [61:0] NAME``_acc_next = \
        $signed({{2{ENGINE.acc[59]}}, ENGINE.acc}) + \
        $signed({{(62-PROD_W){ENGINE.prod0[PROD_W-1]}}, ENGINE.prod0}) + \
        $signed({{(62-PROD_W){ENGINE.prod1[PROD_W-1]}}, ENGINE.prod1}); \
    wire signed [60:0] NAME``_round = $signed({ENGINE.acc[59], ENGINE.acc}) + (61'sd1 <<< (COEFF_W-2)); \
    reg NAME``_check = 0; \
    reg signed [31:0] NAME``_expected = 0; \
    always @(posedge clk) begin \
        if (rst) NAME``_check <= 0; \
        else begin \
            NAME``_check <= measuring && ENGINE.s8_last; \
            if (measuring && ENGINE.s8_last) \
                NAME``_expected <= clamp_value({{4{NAME``_pre[59]}}, NAME``_pre}); \
            if (NAME``_check && (!ENGINE.dvalid_out || ENGINE.data_out !== NAME``_expected)) \
                $fatal(1, `"Fractional output mismatch: NAME`"); \
        end \
    end \
    fir_monitor NAME ( \
        .clk(clk), .rst(rst), .measuring(measuring), \
        .valid(ENGINE.s8_last), \
        .pre({{4{NAME``_pre[59]}}, NAME``_pre}), \
        .wrap((ENGINE.s7_v && !ENGINE.s7_first && \
              (NAME``_acc_next[61:59] != {3{NAME``_acc_next[59]}})) || \
              (ENGINE.s8_last && NAME``_round[60] != NAME``_round[59])) \
    );
// The emitted-output check needs the expected value captured three
// cycles earlier for the same input; `measuring` can rise in between,
// so NAME_captured tracks whether that capture happened.
`define HB_MON(NAME, FILTER) \
    reg [5:0] NAME``_delay = 0; \
    reg NAME``_check = 0; \
    reg [2:0] NAME``_captured = 0; \
    reg signed [31:0] NAME``_expected = 0; \
    wire signed [53:0] NAME``_sum = \
        $signed({{3{FILTER.p0_q[50]}}, FILTER.p0_q}) + \
        $signed({{3{FILTER.p2_q[50]}}, FILTER.p2_q}) + \
        $signed({{3{FILTER.p4_q[50]}}, FILTER.p4_q}) + \
        $signed({{3{FILTER.p6_q[50]}}, FILTER.p6_q}); \
    wire signed [53:0] NAME``_rounded = NAME``_sum + 54'sd65536; \
    always @(posedge clk) begin \
        if (rst) begin NAME``_delay <= 0; NAME``_check <= 0; NAME``_captured <= 0; end \
        else begin \
            NAME``_delay <= {NAME``_delay[4:0], FILTER.in_valid}; \
            NAME``_captured <= {NAME``_captured[1:0], measuring && NAME``_delay[2]}; \
            NAME``_check <= measuring && NAME``_delay[2]; \
            if (measuring && NAME``_delay[2]) \
                NAME``_expected <= clamp_value({{28{FILTER.y_full[35]}}, FILTER.y_full}); \
            if (NAME``_check && FILTER.y_even_q !== NAME``_expected) \
                $fatal(1, `"Halfband monitor alignment failure: NAME`"); \
            if (measuring && NAME``_delay[5] && NAME``_captured[2] && \
                (!FILTER.out_valid || FILTER.out_data !== NAME``_expected)) \
                $fatal(1, `"Halfband emitted output mismatch: NAME`"); \
        end \
    end \
    fir_monitor NAME ( \
        .clk(clk), .rst(rst), .measuring(measuring), \
        .valid(NAME``_delay[2]), .pre({{28{FILTER.y_full[35]}}, FILTER.y_full}), \
        .wrap(NAME``_delay[2] && \
              ((NAME``_sum[53] != NAME``_sum[52]) || \
               (NAME``_rounded[53] != NAME``_rounded[52]))) \
    );

    `FRACTION_MON(fl, dut.eng_l)
    `FRACTION_MON(fr, dut.eng_r)
    `HB_MON(h1l, dut.hb1_l)
    `HB_MON(h1r, dut.hb1_r)
    `HB_MON(h2l, dut.hb2_l)
    `HB_MON(h2r, dut.hb2_r)
    `HB_MON(h3l, dut.hb3_l)
    `HB_MON(h3r, dut.hb3_r)

    integer output_gap = -1;
    always @(posedge clk) begin
        if (rst || !measuring) output_gap <= -1;
        else begin
            if (dv_l !== dv_r) $fatal(1, "Stereo output valid mismatch");
            if (dv_l) begin
                if (output_gap >= 0 && output_gap != 7)
                    $fatal(1, "Unexpected output spacing: %0d cycles", output_gap + 1);
                output_gap <= 0;
            end else if (output_gap >= 0) output_gap <= output_gap + 1;
        end
        if (measuring && (avail_l < 1 || avail_l > 177 || avail_r < 1 || avail_r > 177))
            $fatal(1, "FIFO outside safe range: %0d/%0d", avail_l, avail_r);
        if (measuring && dut.eng_l.s8_last && (^dut.eng_l.acc === 1'bx))
            $fatal(1, "Unknown ASRC accumulator: sample=%h/%h coeff=%h/%h prod=%h/%h addr=%h/%h",
                   dut.eng_l.samp0_d3, dut.eng_l.samp1_d3, dut.eng_l.blend0, dut.eng_l.blend1,
                   dut.eng_l.prod0, dut.eng_l.prod1, dut.eng_l.coeff_addr_a, dut.eng_l.samp_addr0);
    end
    integer fd, scenario = 0, level, freq_index, phase_index;
    real freqs [0:2];
    task automatic print_stage(input string stage_name, input integer count,
        input integer positive, input integer negative, input integer wraps,
        input longint signed min_value, input longint signed max_value,
        input integer expected_count);
        begin
            if (count != expected_count)
                $fatal(1, "Unexpected sample count for %s: %0d, expected %0d",
                       stage_name, count, expected_count);
            if (wraps != 0) $fatal(1, "Accumulator wrapped at %s", stage_name);
            $fwrite(fd, "%0d,%0d,%.9f,%.1f,%.6f,%s,%0d,%0d,%0d,%0d,%0d,%0d\n",
                scenario, signal_kind, amplitude, frequency, phase, stage_name,
                count, positive, negative, wraps, min_value, max_value);
            $display("  %-5s samples=%0d clips=+%0d/-%0d pre=[%0d,%0d]",
                stage_name, count, positive, negative, min_value, max_value);
        end
    endtask
`define REPORT(M, N) print_stage(`"M`", M.count, M.positive, M.negative, M.wraps, M.min_value, M.max_value, N);
    task automatic run_case(input integer kind, input real gain,
                            input real hz, input real start_phase);
        begin
            @(negedge clk);
            rst = 1; measuring = 0; valid = 0;
            signal_kind = kind; amplitude = gain; frequency = hz; phase = start_phase;
            input_index = 0; cycle_index = 0;
            repeat (8) @(negedge clk);
            rst = 0;
            wait (input_index == 300);
            @(negedge clk);
            if (!dut.eng_l.primed || !dut.eng_r.primed ||
                avail_l < 1 || avail_l > 177 || avail_r < 1 || avail_r > 177)
                $fatal(1, "ASRC FIFO was not safely primed");
            measuring = 1;
            wait (input_index == 750);
            @(negedge clk);
            measuring = 0;
            $display("case=%0d kind=%0d gain=%f hz=%f phase=%f",
                     scenario, kind, gain, hz, start_phase);
            `REPORT(fl, 3600) `REPORT(fr, 3600)
            `REPORT(h1l, 3600) `REPORT(h1r, 3600)
            `REPORT(h2l, 7200) `REPORT(h2r, 7200)
            `REPORT(h3l, 14400) `REPORT(h3r, 14400)
            scenario = scenario + 1;
        end
    endtask

    initial begin
        freqs[0] = 1000.0; freqs[1] = 10000.0; freqs[2] = 19000.0;
        fd = $fopen("fir_saturation.csv", "w");
        if (fd == 0) $fatal(1, "Cannot open fir_saturation.csv");
        $fwrite(fd, "case,kind,gain,frequency_hz,phase_rad,stage,samples,positive_clips,negative_clips,wraps,min_pre,max_pre\n");
        run_case(0, 1.0, 0.0, 0.0);
        for (level = 0; level < 3; level = level + 1) begin
            amplitude = $pow(10.0, -level / 20.0);
            run_case(1, amplitude, 0.0, 0.0);
            for (freq_index = 0; freq_index < 3; freq_index = freq_index + 1)
                for (phase_index = 0; phase_index < 2; phase_index = phase_index + 1)
                    run_case(2, amplitude, freqs[freq_index],
                             phase_index * 0.3926990816987242);
            // The +,+,-,- pattern samples a 12 kHz sine with a
            // 3.01 dB intersample peak relative to its sampled peak.
            run_case(3, amplitude, 12000.0, 0.7853981633974483);
        end
        $fclose(fd);
        $display("PASS: %0d cases, stereo four-stage pre-clamp measurement", scenario);
        $finish;
    end
endmodule

module fir_monitor (
    input wire clk, rst, measuring, valid, wrap,
    input wire signed [63:0] pre
);
    integer count = 0, positive = 0, negative = 0, wraps = 0;
    reg signed [63:0] min_value = 64'sh7fffffffffffffff;
    reg signed [63:0] max_value = 64'sh8000000000000000;
    always @(posedge clk) begin
        if (rst) begin
            count = 0; positive = 0; negative = 0; wraps = 0;
            min_value = 64'sh7fffffffffffffff;
            max_value = 64'sh8000000000000000;
        end else if (measuring) begin
            if (wrap) wraps = wraps + 1;
            if (valid) begin
                if (^pre === 1'bx) $fatal(1, "Unknown filter output %m: pre=%h", pre);
                count = count + 1;
                if (pre > 64'sd2147483647) positive = positive + 1;
                if (pre < -64'sd2147483648) negative = negative + 1;
                if (pre < min_value) min_value = pre;
                if (pre > max_value) max_value = pre;
            end
        end
    end
endmodule
`default_nettype wire
