`timescale 1ns / 1ps
`default_nettype none

// Focused check of the pre-ASRC headroom attenuator:
//   - 0 dB is an exact pass-through
//   - 1/2/3.2 dB match round-half-up(x * Q23 gain) for edge and random values
//   - |out| <= |in| (no overflow at either rail)
//   - code changes cross from an unrelated clock without the sclk side ever
//     adopting a code that was not written
//   - the setting survives a pipeline reset (clock-family switch)
module input_attenuator_tb;

    reg mclk = 1'b0;
    reg sclk = 1'b0;
    always #(20.345) mclk = ~mclk;   // ~24.576 MHz
    always #(22.144) sclk = ~sclk;   // ~22.579 MHz

    reg prst = 1'b1;
    reg [1:0] atten_ctrl = 2'd0;
    reg toggle = 1'b0;
    reg signed [31:0] in_l = 32'sd0;
    reg signed [31:0] in_r = 32'sd0;
    wire signed [31:0] out_l;
    wire signed [31:0] out_r;
    wire [1:0] atten;

    input_attenuator #(.WIDTH(32)) dut (
        .clk                      (sclk),
        .rst                      (prst),
        .atten_async              (atten_ctrl),
        .atten_update_toggle_async(toggle),
        .in_left                  (in_l),
        .in_right                 (in_r),
        .out_left                 (out_l),
        .out_right                (out_r),
        .atten                    (atten)
    );

    integer failures = 0;
    integer checks = 0;

    function [23:0] gain_of(input [1:0] code);
        case (code)
            2'd1: gain_of = 24'd7476355;
            2'd2: gain_of = 24'd6663308;
            2'd3: gain_of = 24'd5803499;
            default: gain_of = 24'd8388608;
        endcase
    endfunction

    function signed [31:0] model(input signed [31:0] x, input [1:0] code);
        reg signed [63:0] p;
        begin
            if (code == 2'd0) begin
                model = x;
            end else begin
                p = x * $signed({1'b0, gain_of(code)}) + 64'sd4194304;
                model = p >>> 23;
            end
        end
    endfunction

    function [31:0] mag(input signed [31:0] x);
        mag = x[31] ? -x : x;
    endfunction

    task check_value(input signed [31:0] x);
        reg signed [31:0] exp_l, exp_r;
        begin
            @(negedge sclk);
            in_l = x;
            in_r = -x;
            #1;
            exp_l = model(x, atten);
            exp_r = model(-x, atten);
            checks = checks + 1;
            if (out_l !== exp_l || out_r !== exp_r ||
                ({1'b0, mag(out_l)} > {1'b0, mag(x)}) ||
                ({1'b0, mag(out_r)} > {1'b0, mag(-x)})) begin
                $display("FAIL code=%0d x=%0d out=%0d/%0d exp=%0d/%0d",
                         atten, x, out_l, out_r, exp_l, exp_r);
                failures = failures + 1;
            end
        end
    endtask

    task write_code(input [1:0] code);
        begin
            @(posedge mclk);
            atten_ctrl <= code;
            toggle     <= ~toggle;
            @(posedge mclk);
        end
    endtask

    task wait_code(input [1:0] code);
        integer n;
        begin
            n = 0;
            while (atten !== code && n < 20) begin
                @(posedge sclk);
                n = n + 1;
            end
            #1;
            if (atten !== code) begin
                $display("FAIL code %0d not adopted (atten=%0d)", code, atten);
                failures = failures + 1;
            end
        end
    endtask

    // Every value seen on the sclk side must be a value that was written.
    reg [3:0] written = 4'b0001;
    always @(posedge sclk) begin
        if (!written[atten]) begin
            $display("FAIL illegal intermediate code %0d at %0t", atten, $time);
            failures = failures + 1;
        end
    end

    integer c, i;
    integer expected_gain;

    initial begin
        $display("=== input_attenuator_tb ===");
        repeat (5) @(posedge sclk);
        prst = 1'b0;
        repeat (5) @(posedge sclk);

        if (atten !== 2'd0) begin
            $display("FAIL default code %0d", atten);
            failures = failures + 1;
        end

        for (c = 0; c < 4; c = c + 1) begin
            expected_gain = $rtoi($pow(10.0, -((c == 3) ? 3.2 : c) / 20.0)
                                  * 8388608.0 + 0.5);
            if (gain_of(c[1:0]) != expected_gain) begin
                $display("FAIL code %0d gain=%0d expected=%0d",
                         c, gain_of(c[1:0]), expected_gain);
                failures = failures + 1;
            end
            written[c] = 1'b1;
            write_code(c[1:0]);
            wait_code(c[1:0]);
            check_value(32'sh7fffffff);
            check_value(-32'sh7fffffff - 1);
            check_value(32'sd0);
            check_value(32'sd1);
            check_value(-32'sd1);
            check_value(32'sd2);
            check_value(32'sd4194304);
            check_value(32'sd1073741824);
            for (i = 0; i < 500; i = i + 1)
                check_value($random);
            $display("code %0d: gain=%0d (%f dB) pass", c, gain_of(c[1:0]),
                     20.0 * $log10(gain_of(c[1:0]) / 8388608.0));
        end

        // Rapid 1 -> 2 -> 1 -> 2 transitions: 0 or 3 must never appear.
        written = 4'b1010;
        write_code(2'd1);
        wait_code(2'd1);
        written = 4'b0010;
        repeat (3) @(posedge sclk);
        written = 4'b0110;
        for (i = 0; i < 40; i = i + 1) begin
            write_code((i % 2) ? 2'd1 : 2'd2);
            repeat (i % 7) @(posedge mclk);
        end
        repeat (20) @(posedge sclk);

        // Setting must survive a pipeline reset without a new write.
        written = 4'b1111;
        write_code(2'd3);
        wait_code(2'd3);
        @(negedge sclk) prst = 1'b1;
        repeat (4) @(posedge sclk);
        @(negedge sclk) prst = 1'b0;
        repeat (3) @(posedge sclk);
        #1;
        if (atten !== 2'd3) begin
            $display("FAIL setting lost across prst (atten=%0d)", atten);
            failures = failures + 1;
        end

        if (failures == 0)
            $display("PASS: %0d datapath checks, CDC and reset checks passed", checks);
        else
            $display("FAIL: %0d failures", failures);
        $finish;
    end
endmodule

`default_nettype wire
