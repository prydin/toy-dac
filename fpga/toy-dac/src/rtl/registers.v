`timescale 1ns / 1ps
`default_nettype none

// I2C DAC register map
// ====================
// This block implements the FPGA-side, addressable I2C register map for the
// DAC control/status interface. It is exposed on the 7-bit address 0x60.
//
// Protocol:
//   - single-byte register pointer, no auto-increment
//   - register read: START, slave addr + R, then read 1 byte
//   - register write: START, slave addr + W, reg pointer, data byte
//   - registers 0x03, 0x0C and 0x12..0x16 are writable; the others are read-only
//
// Register 0x00 — RATE_STATUS (RO)
//   Bit 7: family flag, 0 = 44.1 kHz family, 1 = 48 kHz family
//   Bits 6:0: family-multiple / selected-rate code
//     0x00 = no lock / unsupported / 32 kHz case
//     0x01 = 44.1 kHz
//     0x81 = 48 kHz
//   This is derived from rate_manager/rate_detect on mclk and reflects the
//   current audio family classification.
//
// Register 0x01 — FIFO_FULLNESS (RO)
//   8-bit scaled FIFO occupancy from the ASRC ring buffer, scaled so the
//   servo setpoint (FIFO_SETPOINT samples) reads 0x80 = 50%:
//   asrc_samp_avail_l * 128 / FIFO_SETPOINT, saturated at 0xFF. With the
//   setpoint at 89, 0xFF is reached at ~177 samples, the top of the ASRC's
//   safe range. The raw count is in 0x0A/0x0B.
//   Crosses from sclk to mclk in the same handshake mailbox as 0x04..0x0B,
//   so every bit belongs to the same sample.
//
// Register 0x02 — STATUS (RO)
//   Bit 0: underrun sticky flag
//   Bit 1: overrun sticky flag
//   Bits 7:2: reserved = 0
//   The flags are latched for roughly 1 second after the ASRC enters the
//   unsafe ring-buffer conditions (empty or near-full).
//
// Register 0x03 — CTRL (RW)
//   Bit 0: dither enable (same as btn[1]/dither_en)
//   Bit 1: test-tone mode. Reads 1 in MODE_DDS, else 0. Writing 1 selects
//          MODE_DDS; writing 0 while in MODE_DDS selects MODE_I2S; writing
//          the value it reads leaves the mode alone, so DC/OFF modes set by
//          the button survive a read-modify-write of the other bits.
//   Bit 2: I2S ASRC and interpolation bypass (0 = enabled, 1 = bypassed)
//   Bit 3: output mute control (forces DAC output pins low)
//   Bit 4: input mute control (forces I2S input samples to zero before ASRC)
//   Bits 6:5: input attenuation before the ASRC/interpolation filters,
//             0 = 0 dB (default), 1 = -1 dB, 2 = -2 dB, 3 = -3.2 dB. Provides
//             headroom for inter-sample overshoot; not compensated later.
//   Bit 7: return-to-zero output coding (diagnostic, default 0 = NRZ). Each
//          modulator bit drives P=bit/N=~bit for one sclk, then both legs low
//          for one sclk, so every bit has exactly two edges. Output is 6 dB lower.
//   The register is read back as the current control state and written via the
//   I2C slave's reg3_wdata/reg3_wr pulse into the housekeeping logic in root.v.
//
// Register 0x04 — SERVO_ERROR_LO (RO)
//   Low byte of signed two's-complement FIFO error, in samples.
// Register 0x05 — SERVO_ERROR_HI (RO)
//   High byte of signed two's-complement FIFO error, in samples. Reconstruct
//   error as a signed 16-bit value; positive means above the 128-sample target.
//
// Register 0x06..0x09 — SERVO_STEP_ADJ (RO)
//   Four little-endian bytes of the signed two's-complement ASRC step
//   adjustment. Positive values mean the servo is increasing consumption.
//
// Register 0x0A — SERVO_FIFO_COUNT_LO (RO)
// Register 0x0B — SERVO_FIFO_COUNT_HI (RO)
//   The exact FIFO count presented to the servo, little-endian. This is a
//   diagnostic comparison against FIFO_FULLNESS.
//
//   Multi-byte values (0x04..0x05, 0x06..0x09, 0x0A..0x0B, 0x0D..0x10) are
//   coherent when read lowest address first: reading the low byte latches
//   the upper bytes, and reads of the upper bytes return that latch.
//
// Register 0x0C — VOLUME (RW)
//   Attenuation in 0.5 dB steps: 0x00 = 0 dB, 0x01 = -0.5 dB, ...,
//   0xFE = -127 dB, and 0xFF = mute. One value controls both channels.
//
// Register 0x0D..0x10 — INPUT_RATE_HZ (RO)
//   Unsigned 32-bit little-endian count of LRCLK rising edges in one
//   selected-clock second. Read 0x0D first to latch a coherent snapshot,
//   then read 0x0E, 0x0F and 0x10. Zero means no edges or not yet valid.
//   The result is relative to the selected oscillator, with 1 Hz
//   quantization and oscillator accuracy; it is not an absolute standard.
//
// Register 0x11 — INPUT_BITS (RO)
//   Observed left-aligned PCM precision, 1..30 or 32; zero means no
//   nonzero samples or no complete measurement. 32 denotes activity at
//   bit 1; the receiver forces bit 0 to zero, so 31 and 32 are indistinguishable.
//
// Register 0x12..0x13 — ISI_COMP_L (RW), 0x14..0x15 — ISI_COMP_R (RW)
//   Signed 16-bit little-endian ISI compensation coefficient per channel,
//   LSB = 2^-22 of modulator full scale (dac.v ISI_LSB_LOG2). 0 = off.
//   Write the low byte first: it is staged, and the value takes effect
//   when the high byte is written. Reads return the active value.
//   Tune on the bench for minimum H2; the sign depends on the hardware.
//
// Register 0x16 — TEST (RW, diagnostic, resets to 0)
//   Bit 0: silence left channel (its modulator input is forced to zero;
//          the modulator keeps running, so the outputs carry idle noise)
//   Bit 1: silence right channel (same for the right modulator)
//   Bits 7:2: reserved, write 0
//   Lets a single-channel tone test show how much of a channel's H2 and
//   noise comes from the other channel through analog coupling.
//
// Notes:
//   - This interface uses the open-drain SDA line and does not clock-stretch.
//   - The slave is intentionally a minimal protocol implementation: no
//     auto-increment, no multiple-byte burst reads, and no slave clock stretch.
module registers #(
    parameter integer SCLK_HZ_NOM = 22_579_200,
    parameter integer SCLK_HZ_48 = 24_576_000,
    // ASRC servo setpoint (samples). Register 0x01 reads 50% here.
    parameter integer FIFO_SETPOINT = 89
)(
    input  wire        mclk,
    input  wire        rst,
    input  wire        sclk,
    input  wire        prst,
    input  wire        family_sclk,
    input  wire        lrclk_pos_edge,
    input  wire [31:0] input_left,
    input  wire [31:0] input_right,
    input  wire        input_left_valid,
    input  wire        input_right_valid,
    input  wire        rate_locked,
    input  wire [1:0]  rate_code,
    input  wire        asrc_enable,
    input  wire [15:0] asrc_samp_avail_l,
    input  wire [15:0] asrc_samp_avail_r,
    input  wire        dither_en,
    input  wire [1:0]  mode,
    input  wire        bypass_interp_ctrl,
    input  wire        output_mute_ctrl,
    input  wire        input_mute_ctrl,
    input  wire [1:0]  input_atten_ctrl,
    input  wire        rz_ctrl,
    input  wire signed [15:0] servo_error,
    input  wire signed [31:0] servo_step_adj,
    input  wire        [15:0] servo_fifo_count,
    inout  wire        i2c_scl,
    inout  wire        i2c_sda,
    output wire        i2c_reg3_wr,
    output wire [7:0]  i2c_reg3_wdata,
    output reg  [7:0]  volume_target = 8'd0,
    output reg          volume_update_toggle = 1'b0,
    output reg  signed [15:0] isi_comp_l = 16'sd0,
    output reg  signed [15:0] isi_comp_r = 16'sd0,
    output reg          isi_update_toggle = 1'b0,
    output reg  [1:0]   chan_silence = 2'b00
);

    // 0x00 sample-rate byte: bit7=family (0=44.1k, 1=48k),
    // bits6:0=multiple of the family base rate.
    reg [7:0] i2c_reg0_rate;
    always @(*) begin
        if (!rate_locked)
            i2c_reg0_rate = 8'h00;
        else case (rate_code)
            2'd1:    i2c_reg0_rate = 8'h01;
            2'd2:    i2c_reg0_rate = 8'h81;
            default: i2c_reg0_rate = 8'h00;
        endcase
    end

    // Hold each completed count stable until the mclk domain acknowledges
    // its toggle. Reset discards a partial interval on a clock switch.
    localparam integer RATE_WINDOW_MAX =
        (SCLK_HZ_NOM > SCLK_HZ_48) ? SCLK_HZ_NOM : SCLK_HZ_48;
    localparam integer RATE_WINDOW_W = $clog2(RATE_WINDOW_MAX + 1);
    reg [RATE_WINDOW_W-1:0] rate_window = 0;
    reg [31:0] rate_edges = 0;
    reg [31:0] rate_mailbox = 0;
    reg [31:0] input_bits_seen = 0;
    reg [5:0] input_bits_mailbox = 0;
    wire [31:0] current_input_bits =
        (input_left_valid ? input_left : 32'd0) |
        (input_right_valid ? input_right : 32'd0);
    wire [31:0] completed_input_bits = input_bits_seen | current_input_bits;

    function [5:0] observed_bits(input [31:0] bits_seen);
        integer bit_index;
        begin
            observed_bits = 0;
            for (bit_index = 31; bit_index >= 1; bit_index = bit_index - 1)
                if (bits_seen[bit_index])
                    observed_bits = 32 - bit_index;
            if (bits_seen[1])
                observed_bits = 32;
        end
    endfunction
    reg rate_request = 0;
    reg rate_ack = 0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] rate_ack_sync = 0;
    wire [RATE_WINDOW_W-1:0] rate_window_limit =
        family_sclk ? SCLK_HZ_48 - 1 : SCLK_HZ_NOM - 1;
    always @(posedge sclk) begin
        if (prst) begin
            rate_window   <= 0;
            rate_edges    <= 0;
            rate_mailbox  <= 0;
            input_bits_seen <= 0;
            input_bits_mailbox <= 0;
            rate_request  <= 0;
            rate_ack_sync <= 0;
        end else begin
            rate_ack_sync <= {rate_ack_sync[0], rate_ack};
            if (rate_window == rate_window_limit) begin
                rate_window <= 0;
                rate_edges <= 0;
                input_bits_seen <= 0;
                if (rate_request == rate_ack_sync[1]) begin
                    rate_mailbox <= rate_edges + {31'd0, lrclk_pos_edge};
                    input_bits_mailbox <= observed_bits(completed_input_bits);
                    rate_request <= ~rate_request;
                end
            end else begin
                rate_window <= rate_window + 1'b1;
                input_bits_seen <= completed_input_bits;
                if (lrclk_pos_edge)
                    rate_edges <= rate_edges + 1'b1;
            end
        end
    end

    (* ASYNC_REG = "TRUE" *) reg [1:0] rate_reset_sync = 2'b11;
    always @(posedge mclk or posedge prst) begin
        if (prst)
            rate_reset_sync <= 2'b11;
        else
            rate_reset_sync <= {rate_reset_sync[0], 1'b0};
    end
    (* ASYNC_REG = "TRUE" *) reg [2:0] rate_request_sync = 0;
    (* ASYNC_REG = "TRUE" *) reg [31:0] rate_mailbox_meta = 0;
    (* ASYNC_REG = "TRUE" *) reg [31:0] rate_mailbox_sync = 0;
    (* ASYNC_REG = "TRUE" *) reg [5:0] input_bits_meta = 0;
    (* ASYNC_REG = "TRUE" *) reg [5:0] input_bits_sync = 0;
    reg [31:0] input_rate_mclk = 0;
    reg [5:0] input_bits_mclk = 0;
    always @(posedge mclk) begin
        if (rst || rate_reset_sync[1]) begin
            rate_request_sync <= 0;
            rate_mailbox_meta <= 0;
            rate_mailbox_sync <= 0;
            input_bits_meta <= 0;
            input_bits_sync <= 0;
            rate_ack <= 0;
            input_rate_mclk <= 0;
            input_bits_mclk <= 0;
        end else begin
            rate_mailbox_meta <= rate_mailbox;
            rate_mailbox_sync <= rate_mailbox_meta;
            input_bits_meta <= input_bits_mailbox;
            input_bits_sync <= input_bits_meta;
            rate_request_sync <= {rate_request_sync[1:0], rate_request};
            if (rate_request_sync[2] != rate_ack) begin
                input_rate_mclk <= rate_mailbox_sync;
                input_bits_mclk <= input_bits_sync;
                rate_ack <= rate_request_sync[2];
            end
        end
    end

    // 0x01 and 0x04..0x0B are multi-bit sclk values that change while they
    // are polled. Sending them bit by bit through 2-FF synchronizers can
    // capture a mix of old and new bits, so they cross in one toggle-
    // handshake mailbox, like the input-rate count above: sclk loads the
    // mailbox and toggles diag_request, and the mailbox holds still until
    // mclk has copied it and returned the toggle. One round trip takes a
    // handful of clocks, so the registers still track the servo closely.
    localparam integer DIAG_W = 72;
    // avail * 128 / FIFO_SETPOINT as a multiply by a Q8 reciprocal,
    // rounded; anything at or above 2*FIFO_SETPOINT saturates.
    localparam integer FULL_K = (128 * 256 + FIFO_SETPOINT / 2) / FIFO_SETPOINT;
    wire [8:0]  fifo_avail_clamp =
        (asrc_samp_avail_l > 16'd511) ? 9'd511 : asrc_samp_avail_l[8:0];
    wire [18:0] fifo_fullness_q8 = fifo_avail_clamp * FULL_K[9:0] + 19'd128;
    wire [7:0] fifo_fullness_sclk =
        (fifo_fullness_q8[18:8] > 11'd255) ? 8'hFF : fifo_fullness_q8[15:8];
    wire [DIAG_W-1:0] diag_sclk =
        {fifo_fullness_sclk, servo_fifo_count, servo_step_adj, servo_error};
    reg [DIAG_W-1:0] diag_mailbox = 0;
    reg diag_request = 0;
    reg diag_ack = 0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] diag_ack_sync = 0;
    always @(posedge sclk) begin
        if (prst) begin
            diag_mailbox  <= 0;
            diag_request  <= 0;
            diag_ack_sync <= 0;
        end else begin
            diag_ack_sync <= {diag_ack_sync[0], diag_ack};
            if (diag_request == diag_ack_sync[1]) begin
                diag_mailbox <= diag_sclk;
                diag_request <= ~diag_request;
            end
        end
    end

    // The mailbox is stable for at least three mclk cycles before the
    // request edge is seen here, so it can be sampled without its own
    // synchronizer (the clock groups are asynchronous, so no timing is
    // checked on this path).
    (* ASYNC_REG = "TRUE" *) reg [2:0] diag_request_sync = 0;
    reg [DIAG_W-1:0] diag_mclk = 0;
    always @(posedge mclk) begin
        if (rst || rate_reset_sync[1]) begin
            diag_request_sync <= 0;
            diag_ack          <= 0;
            diag_mclk         <= 0;
        end else begin
            diag_request_sync <= {diag_request_sync[1:0], diag_request};
            if (diag_request_sync[2] != diag_ack) begin
                diag_mclk <= diag_mailbox;
                diag_ack  <= diag_request_sync[2];
            end
        end
    end
    wire [7:0]  fifo_fullness_mclk    = diag_mclk[71:64];
    wire [15:0] servo_fifo_count_mclk = diag_mclk[63:48];
    wire [31:0] servo_step_adj_mclk   = diag_mclk[47:16];
    wire [15:0] servo_error_mclk      = diag_mclk[15:0];

    // 0x02 status is held for about one second after either ASRC rail is hit.
    wire asrc_overrun_event  = asrc_enable &&
        ((asrc_samp_avail_l >= 16'd192) || (asrc_samp_avail_r >= 16'd192));
    wire asrc_underrun_event = asrc_enable &&
        ((asrc_samp_avail_l == 16'd0) || (asrc_samp_avail_r == 16'd0));

    localparam integer STATUS_HOLD_CYCLES = SCLK_HZ_NOM;
    localparam integer STATUS_HOLD_W = $clog2(STATUS_HOLD_CYCLES + 1);
    reg [STATUS_HOLD_W-1:0] overrun_hold  = {STATUS_HOLD_W{1'b0}};
    reg [STATUS_HOLD_W-1:0] underrun_hold = {STATUS_HOLD_W{1'b0}};
    always @(posedge sclk) begin
        if (prst) begin
            overrun_hold  <= {STATUS_HOLD_W{1'b0}};
            underrun_hold <= {STATUS_HOLD_W{1'b0}};
        end else begin
            if (asrc_overrun_event)
                overrun_hold <= STATUS_HOLD_CYCLES[STATUS_HOLD_W-1:0];
            else if (overrun_hold != 0)
                overrun_hold <= overrun_hold - 1'b1;

            if (asrc_underrun_event)
                underrun_hold <= STATUS_HOLD_CYCLES[STATUS_HOLD_W-1:0];
            else if (underrun_hold != 0)
                underrun_hold <= underrun_hold - 1'b1;
        end
    end

    wire overrun_sticky_sclk  = (overrun_hold != 0);
    wire underrun_sticky_sclk = (underrun_hold != 0);
    (* ASYNC_REG = "TRUE" *) reg [1:0] overrun_sync  = 2'b0;
    (* ASYNC_REG = "TRUE" *) reg [1:0] underrun_sync = 2'b0;
    always @(posedge mclk) begin
        overrun_sync  <= {overrun_sync[0], overrun_sticky_sclk};
        underrun_sync <= {underrun_sync[0], underrun_sticky_sclk};
    end
    wire [7:0] i2c_reg2_status = {6'b0, underrun_sync[1], overrun_sync[1]};

    wire [7:0] i2c_reg3_rdata = {rz_ctrl, input_atten_ctrl, input_mute_ctrl, output_mute_ctrl,
                                 bypass_interp_ctrl, (mode == 2'd1), dither_en};
    wire [7:0] i2c_reg4_servo_error_lo = servo_error_mclk[7:0];
    wire [7:0] i2c_reg5_servo_error_hi = servo_error_mclk[15:8];
    wire [7:0] i2c_reg6_step_adj_b0 = servo_step_adj_mclk[7:0];
    wire [7:0] i2c_reg7_step_adj_b1 = servo_step_adj_mclk[15:8];
    wire [7:0] i2c_reg8_step_adj_b2 = servo_step_adj_mclk[23:16];
    wire [7:0] i2c_reg9_step_adj_b3 = servo_step_adj_mclk[31:24];
    wire [7:0] i2c_reg10_servo_fifo_count_lo = servo_fifo_count_mclk[7:0];
    wire [7:0] i2c_reg11_servo_fifo_count_hi = servo_fifo_count_mclk[15:8];
    wire [7:0] i2c_reg12_wdata;
    wire       i2c_reg12_wr;

    always @(posedge mclk) begin
        if (rst) begin
            volume_target        <= 8'd0;
            volume_update_toggle <= 1'b0;
        end else if (i2c_reg12_wr) begin
            volume_target        <= i2c_reg12_wdata;
            volume_update_toggle <= ~volume_update_toggle;
        end
    end

    wire [1:0] isi_waddr;
    wire [7:0] isi_wdata;
    wire       isi_wr;
    reg  [7:0] isi_lo_stage_l = 8'd0, isi_lo_stage_r = 8'd0;
    always @(posedge mclk) begin
        if (rst) begin
            isi_comp_l        <= 16'sd0;
            isi_comp_r        <= 16'sd0;
            isi_lo_stage_l    <= 8'd0;
            isi_lo_stage_r    <= 8'd0;
            isi_update_toggle <= 1'b0;
        end else if (isi_wr) begin
            case (isi_waddr)
                2'd0: isi_lo_stage_l <= isi_wdata;
                2'd1: begin
                    isi_comp_l        <= {isi_wdata, isi_lo_stage_l};
                    isi_update_toggle <= ~isi_update_toggle;
                end
                2'd2: isi_lo_stage_r <= isi_wdata;
                2'd3: begin
                    isi_comp_r        <= {isi_wdata, isi_lo_stage_r};
                    isi_update_toggle <= ~isi_update_toggle;
                end
            endcase
        end
    end

    wire [7:0] i2c_reg22_wdata;
    wire       i2c_reg22_wr;
    always @(posedge mclk) begin
        if (rst)
            chan_silence <= 2'b00;
        else if (i2c_reg22_wr)
            chan_silence <= i2c_reg22_wdata[1:0];
    end

    wire i2c_sda_oe;
    assign i2c_scl = 1'bz;
    assign i2c_sda = i2c_sda_oe ? 1'b0 : 1'bz;

    i2c_slave #(
        .I2C_ADDR(7'h60)
    ) i2c_inst (
        .clk       (mclk),
        .rst       (rst),
        .scl_in    (i2c_scl),
        .scl_oe    (),
        .sda_in    (i2c_sda),
        .sda_oe    (i2c_sda_oe),
        .reg0_rdata(i2c_reg0_rate),
        .reg1_rdata(fifo_fullness_mclk),
        .reg2_rdata(i2c_reg2_status),
        .reg3_rdata(i2c_reg3_rdata),
        .reg4_rdata(i2c_reg4_servo_error_lo),
        .reg5_rdata(i2c_reg5_servo_error_hi),
        .reg6_rdata(i2c_reg6_step_adj_b0),
        .reg7_rdata(i2c_reg7_step_adj_b1),
        .reg8_rdata(i2c_reg8_step_adj_b2),
        .reg9_rdata(i2c_reg9_step_adj_b3),
        .reg10_rdata(i2c_reg10_servo_fifo_count_lo),
        .reg11_rdata(i2c_reg11_servo_fifo_count_hi),
        .reg12_rdata(volume_target),
        .input_rate_rdata(input_rate_mclk),
        .input_bits_rdata({2'b00, input_bits_mclk}),
        .isi_rdata ({isi_comp_r, isi_comp_l}),
        .reg3_wdata(i2c_reg3_wdata),
        .reg3_wr   (i2c_reg3_wr),
        .reg12_wdata(i2c_reg12_wdata),
        .reg12_wr   (i2c_reg12_wr),
        .isi_waddr  (isi_waddr),
        .isi_wdata  (isi_wdata),
        .isi_wr     (isi_wr),
        .reg22_rdata({6'b0, chan_silence}),
        .reg22_wdata(i2c_reg22_wdata),
        .reg22_wr   (i2c_reg22_wr)
    );
endmodule

`default_nettype wire