`timescale 1ps / 1fs
`default_nettype none

// Exercises the unmodified production ASRC and servo from reset. The
// input NCO increment is 2^23 + OFFSET_INC, in units of sclk/2^32.
// Audio rows contain the phase and step at the associated MAC launch.
// The output is the left fractional-ASRC engine before the halfbands;
// timestamps are in picoseconds and data_out is signed 32-bit PCM.
// Plusargs: OFFSET_INC, START_MS, CAPTURE_MS, MIN_SWEEPS, AUDIO, SERVO.
// The servo trace is sampled every 10 ms from reset. A nonzero
// MIN_SWEEPS asserts the unwrapped phase drift during capture covers
// the specified number of full cycles relative to the nominal 1:8 step.
// The run includes natural acquisition, not an assumed steady state.
module asrc_spur_tb;
    localparam integer SCLK_HZ = 22579200;
    // The simulator rounds each half-period to 1 fs.
    localparam real HALF_PERIOD_PS = 22144.274;
    localparam real ACTUAL_SCLK_HZ = 1.0e12 / (2.0 * HALF_PERIOD_PS);
    localparam real FS_NOM = 44100.0;
    localparam real TWO32 = 4294967296.0;
    localparam [31:0] STEP_NOM = 32'h20000000;

    reg clk = 0;
    always #(HALF_PERIOD_PS) clk = ~clk;
    reg rst = 1;
    integer offset_inc = 0;
    integer capture_start_ms = 200;
    integer capture_ms = 1000;
    integer min_sweeps = 0;
    reg [8*512-1:0] audio_name = "asrc_spur_audio.csv";
    reg [8*512-1:0] servo_name = "asrc_spur_servo.csv";
    integer audio_file;
    integer servo_file;
    real fs_actual;
    real end_ps;

    initial begin
        if ($value$plusargs("OFFSET_INC=%d", offset_inc)) begin end
        if ($value$plusargs("START_MS=%d", capture_start_ms)) begin end
        if ($value$plusargs("CAPTURE_MS=%d", capture_ms)) begin end
        if ($value$plusargs("MIN_SWEEPS=%d", min_sweeps)) begin end
        if ($value$plusargs("AUDIO=%s", audio_name)) begin end
        if ($value$plusargs("SERVO=%s", servo_name)) begin end
        if (capture_start_ms < 0 || capture_ms <= 0 ||
            offset_inc <= -8388608 || offset_inc >= 2140000000) begin
            $fatal(1, "Invalid simulation parameters");
        end
        fs_actual = (8388608.0 + offset_inc) * ACTUAL_SCLK_HZ / TWO32;
        end_ps = (capture_start_ms + capture_ms) * 1.0e9;
        audio_file = $fopen(audio_name, "w");
        servo_file = $fopen(servo_name, "w");
        if (!audio_file || !servo_file)
            $fatal(1, "Could not open output files");
        $fwrite(audio_file, "index,launch_time_ps,output_time_ps,data_out,phase,step\n");
        $fwrite(servo_file, "time_ps,step,step_adjust,error,fifo_count,primed\n");
        $display("SCLK %.9f Hz, INPUT %.9f Hz, offset increment %0d, start %0d ms, capture %0d ms",
                 ACTUAL_SCLK_HZ, fs_actual, offset_inc, capture_start_ms, capture_ms);
        repeat (16) @(negedge clk);
        rst = 0;
    end

    reg [31:0] producer_acc = 0;
    reg sample_valid = 0;
    reg signed [31:0] sample_data = 0;
    integer input_index = 0;
    reg [32:0] producer_sum;
    always @(negedge clk) begin
        if (rst) begin
            producer_acc = 0;
            sample_valid = 0;
            sample_data = 0;
            input_index = 0;
        end else begin
            producer_sum = {1'b0, producer_acc} + (8388608 + offset_inc);
            producer_acc = producer_sum[31:0];
            sample_valid = producer_sum[32];
            if (sample_valid) begin
                sample_data = $rtoi(1073741823.0 *
                    $sin(2.0 * 3.141592653589793 * 1000.0 * input_index / fs_actual));
                input_index = input_index + 1;
            end
        end
    end

    wire [15:0] avail_l, avail_r, servo_fifo;
    wire [31:0] step;
    wire signed [15:0] servo_error;
    wire signed [31:0] servo_adj;
    asrc #(
        .COEFF_FILE("src/rtl/frac_asrc.mem"),
        .MCLK_HZ(SCLK_HZ),
        .OUT_DIV(64),
        .SAMP_SETPOINT(128),
        .SERVO_UPDATE_HZ(100),
        .SERVO_ENABLE(1),
        .STEP_NOMINAL(STEP_NOM)
    ) dut (
        .clk(clk), .rst(rst), .enable(1'b1),
        .step_nominal_in(STEP_NOM),
        .i2s_left(sample_data), .i2s_right(sample_data),
        .left_valid(sample_valid), .right_valid(sample_valid),
        .dac_left(), .dac_right(), .dac_dv_left(), .dac_dv_right(),
        .dbg_samples_avail_l(avail_l), .dbg_samples_avail_r(avail_r),
        .in_consumed(), .dbg_step(step),
        .dbg_servo_error(servo_error), .dbg_servo_step_adj(servo_adj),
        .dbg_servo_fifo_count(servo_fifo), .adjust()
    );

    // The engine output arrives after the next launch; this small queue
    // preserves the exact phase and step used for each convolution.
    reg [31:0] phase_queue [0:3];
    reg [31:0] step_queue [0:3];
    real time_queue [0:3];
    integer launches = 0;
    integer outputs = 0;
    integer captured = 0;
    integer monitor_div = 0;
    reg signed [63:0] drift = 0;
    reg signed [63:0] min_drift = 0;
    reg signed [63:0] max_drift = 0;
    reg [255:0] phase_seen = 0;

    always @(posedge clk) begin
        if (!rst) begin
            if (dut.out_strobe && !dut.eng_l.s0_active && dut.eng_l.launch_ok) begin
                phase_queue[launches % 4] = dut.eng_l.phase_acc;
                step_queue[launches % 4] = step;
                time_queue[launches % 4] = $realtime;
                launches = launches + 1;
            end
            if (dut.dvalid_l) begin
                if (outputs >= launches || launches - outputs > 4)
                    $fatal(1, "ASRC launch/output queue mismatch");
                if ($realtime >= capture_start_ms * 1.0e9 &&
                    $realtime < end_ps) begin
                    $fwrite(audio_file, "%0d,%.3f,%.3f,%0d,%0d,%0d\n",
                            captured, time_queue[outputs % 4], $realtime,
                            $signed(dut.dout_l), phase_queue[outputs % 4],
                            step_queue[outputs % 4]);
                    phase_seen[phase_queue[outputs % 4][31:24]] = 1'b1;
                    drift = drift + $signed({1'b0, step_queue[outputs % 4]})
                                  - $signed({1'b0, STEP_NOM});
                    if (drift < min_drift) min_drift = drift;
                    if (drift > max_drift) max_drift = drift;
                    captured = captured + 1;
                end
                outputs = outputs + 1;
            end
            if (monitor_div == SCLK_HZ / 100 - 1) begin
                monitor_div = 0;
                $fwrite(servo_file, "%.3f,%0d,%0d,%0d,%0d,%0d\n",
                        $realtime, step, servo_adj, servo_error, servo_fifo,
                        dut.eng_l.primed);
            end else monitor_div = monitor_div + 1;
            if ($realtime >= end_ps) begin
                $fclose(audio_file);
                $fclose(servo_file);
                $display("DONE captured=%0d launches=%0d outputs=%0d drift_span=%0d phase_bins=%0d fifo=%0d step=%0d",
                         captured, launches, outputs, max_drift-min_drift,
                         $countones(phase_seen), avail_l, step);
                if (captured == 0 || !dut.eng_l.primed ||
                    max_drift - min_drift < min_sweeps * 4294967296.0)
                    $fatal(1, "Capture incomplete or requested phase sweep not observed");
                $finish;
            end
        end
    end
endmodule

`default_nettype wire
