`timescale 1ns / 1ps
`default_nettype none

// Passband check for fractional_asrc: feeds a -6 dBFS sine at 44.1k-family
// timing (one input sample per 512 clk, one output strobe per 64 clk), with
// a step 0.25 % above 1/8 so the phase accumulator sweeps every polyphase
// phase (mirrored ones and the sentinel included) and the full alpha range.
// The output is least-squares fitted to a sine at the expected output-time
// grid; the gain must be flat at 1 kHz and 20 kHz (the old 64-tap table was
// -7.7 dB at 20 kHz), and the fit residual (images, spurs, rounding) must
// stay below -90 dBc. Also checks that the MAC keeps up: one output per
// strobe once primed.
module frac_asrc_response_tb;

    localparam integer IN_DIV  = 512;
    localparam integer OUT_DIV = 64;
    localparam real    FS_IN   = 44100.0;
    localparam real    PI      = 3.14159265358979323846;
    localparam real    AMP     = 1073741824.0;      // 2^30 = -6 dBFS
    localparam [31:0]  STEP    = 32'h2000_0000 + 32'h0014_7AE1;   // 1/8 * 1.0025
    localparam integer N_MEAS  = 3600;

    reg clk = 1'b0;
    always #5 clk = ~clk;

    reg  rst = 1'b1;
    reg  signed [31:0] sample_in = 32'sd0;
    reg  sample_valid = 1'b0;
    reg  out_strobe = 1'b0;
    wire signed [31:0] data_out;
    wire dvalid_out;
    wire [15:0] avail;

    fractional_asrc #(.TAPS(80), .COEFF_FILE("frac_asrc.mem")) dut (
        .clk(clk), .rst(rst), .enable(1'b1),
        .sample_in(sample_in), .sample_valid(sample_valid),
        .out_strobe(out_strobe), .step(STEP),
        .data_out(data_out), .dvalid_out(dvalid_out),
        .in_consumed(), .dbg_phase_acc(), .dbg_mac_cyc(),
        .dbg_samples_avail(avail)
    );

    real    f_norm = 0.0;     // tone frequency / FS_IN
    integer in_idx = 0;
    integer cyc    = 0;

    // Input samples and output strobes.
    always @(posedge clk) begin
        if (rst) begin
            cyc <= 0; in_idx <= 0;
            sample_valid <= 1'b0; out_strobe <= 1'b0;
        end else begin
            cyc <= cyc + 1;
            sample_valid <= (cyc % IN_DIV) == 0;
            out_strobe   <= (cyc % OUT_DIV) == 3;
            if ((cyc % IN_DIV) == 0) begin
                sample_in <= $rtoi(AMP * $sin(2.0 * PI * f_norm * in_idx));
                in_idx    <= in_idx + 1;
            end
        end
    end

    // Least-squares fit of y_n = a*sin(w n) + b*cos(w n), w = 2 pi f s.
    real ss, cc, sc, ys, yc, yy, w, a, b, det, amp_out, resid;
    integer n_out, n_strobe, failures = 0;
    reg measuring = 1'b0;

    always @(posedge clk) begin
        if (measuring && out_strobe) n_strobe = n_strobe + 1;
        if (measuring && dvalid_out) begin
            ss = ss + $sin(w * n_out) * $sin(w * n_out);
            cc = cc + $cos(w * n_out) * $cos(w * n_out);
            sc = sc + $sin(w * n_out) * $cos(w * n_out);
            ys = ys + data_out * $sin(w * n_out);
            yc = yc + data_out * $cos(w * n_out);
            yy = yy + (1.0 * data_out) * data_out;
            n_out = n_out + 1;
        end
    end

    task run_tone(input real f_hz, input real max_dev_db);
        real gain_db, resid_dbc;
        begin
            rst = 1'b1; f_norm = f_hz / FS_IN;
            w = 2.0 * PI * f_norm * (STEP / 4294967296.0);
            ss = 0; cc = 0; sc = 0; ys = 0; yc = 0; yy = 0; n_out = 0; n_strobe = 0;
            repeat (4) @(posedge clk);
            rst = 1'b0;
            // Prime (256 inputs) plus settle, then measure.
            wait (dut.primed);
            repeat (OUT_DIV * 200) @(posedge clk);
            @(posedge clk); measuring = 1'b1;
            wait (n_out == N_MEAS);
            @(negedge clk); measuring = 1'b0;
            det = ss * cc - sc * sc;
            a = (ys * cc - yc * sc) / det;
            b = (yc * ss - ys * sc) / det;
            amp_out = $sqrt(a * a + b * b);
            resid = yy - a * ys - b * yc;               // sum of squared residual
            gain_db = 20.0 * $log10(amp_out / AMP);
            resid_dbc = 10.0 * $log10((resid / N_MEAS) / (amp_out * amp_out / 2.0));
            $display("  %0.1f kHz: gain %0.4f dB, residual %0.1f dBc, %0d outputs / %0d strobes, avail %0d",
                     f_hz / 1000.0, gain_db, resid_dbc, n_out, n_strobe, avail);
            if (gain_db > max_dev_db || gain_db < -max_dev_db) begin
                $display("FAIL: gain at %0.1f kHz is %0.4f dB", f_hz / 1000.0, gain_db);
                failures = failures + 1;
            end
            if (resid_dbc > -90.0) begin
                $display("FAIL: residual at %0.1f kHz is %0.1f dBc", f_hz / 1000.0, resid_dbc);
                failures = failures + 1;
            end
            if (n_strobe - n_out > 1 || n_out - n_strobe > 1) begin
                $display("FAIL: %0d strobes but %0d outputs", n_strobe, n_out);
                failures = failures + 1;
            end
        end
    endtask

    initial begin
        $display("=== frac_asrc_response_tb ===");
        run_tone(1000.0, 0.01);
        run_tone(10000.0, 0.01);
        run_tone(20000.0, 0.02);
        if (failures == 0) $display("PASS: ASRC passband flat to 20 kHz");
        else               $display("FAIL: %0d checks failed", failures);
        $finish;
    end
endmodule

`default_nettype wire
