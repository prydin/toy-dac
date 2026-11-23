`timescale 1ns / 1ps
`default_nettype none

module dds_frequency_tb;
    reg clk44 = 0, clk48 = 0;
    always #22.144274 clk44 = ~clk44;
    always #20.345052 clk48 = ~clk48;

    reg family = 0;
    wire [31:0] data44, data48;
    wire valid44, valid48;
    dds #(.ACLK_HZ(22_579_200), .ACLK_HZ_48(24_576_000)) dut44 (
        .aclk(clk44), .family_48(family),
        .m_axis_data_tvalid(valid44), .m_axis_data_tdata(data44)
    );
    dds #(.ACLK_HZ(22_579_200), .ACLK_HZ_48(24_576_000)) dut48 (
        .aclk(clk48), .family_48(1'b1),
        .m_axis_data_tvalid(valid48), .m_axis_data_tdata(data48)
    );

    integer crosses44 = 0, crosses48 = 0;
    realtime first44, last44, first48, last48;
    reg previous44 = 0, previous48 = 0;
    real frequency44, frequency48;

    always @(negedge clk44) begin
        if (!valid44 || data44[31:26] !== 0)
            $fatal(1, "Invalid 44.1k-family DDS output");
        if (previous44 && !data44[25]) begin
            if (crosses44 == 0) first44 = $realtime;
            last44 = $realtime;
            crosses44 = crosses44 + 1;
        end
        previous44 = data44[25];
    end
    always @(negedge clk48) begin
        if (!valid48 || data48[31:26] !== 0)
            $fatal(1, "Invalid 48k-family DDS output");
        if (previous48 && !data48[25]) begin
            if (crosses48 == 0) first48 = $realtime;
            last48 = $realtime;
            crosses48 = crosses48 + 1;
        end
        previous48 = data48[25];
    end

    reg [31:0] saved_phase;
    initial begin
        #5_500_000;
        if (crosses44 < 5 || crosses48 < 5)
            $fatal(1, "Insufficient measured DDS cycles");
        frequency44 = (crosses44 - 1) * 1.0e9 / (last44 - first44);
        frequency48 = (crosses48 - 1) * 1.0e9 / (last48 - first48);
        if (frequency44 < 999.9 || frequency44 > 1000.1 ||
            frequency48 < 999.9 || frequency48 > 1000.1)
            $fatal(1, "DDS frequency out of tolerance: %f / %f Hz",
                   frequency44, frequency48);

        @(negedge clk44);
        saved_phase = dut44.phase;
        family = 1;
        @(posedge clk44);
        #1;
        if (dut44.phase !== (saved_phase + dut44.PHASE_INC_48))
            $fatal(1, "Family switch failed to preserve phase");
        @(negedge clk44);
        saved_phase = dut44.phase;
        family = 0;
        @(posedge clk44);
        #1;
        if (dut44.phase !== (saved_phase + dut44.PHASE_INC))
            $fatal(1, "Switch back failed to preserve phase");
        $display("PASS: frequencies %f / %f Hz; phase-continuous family selection",
                 frequency44, frequency48);
        $finish;
    end
endmodule

`default_nettype wire
