module top(
    input wire clk,             // 12MHz clock from crystal
    output wire dac_out_l,      // left DAC delta/sigma out (+)
    output wire dac_out_r,      // right DAC delta/sigma out (+)
    output wire dac_out_ln,     // left DAC delta/sigma out (−), complement of dac_out_l
    output wire dac_out_rn,     // right DAC delta/sigma out (−), complement of dac_out_r
    output wire debug1,         // ASRC servo-adjust pulse (see "Debug pins" below)
    output wire debug2,         // Unused debug output, held low
    output wire debug3,         // I2S frame-size anomaly
    output wire debug4,         // I2S near-zero left sample
    input wire bclk,            // I2S bit clock
    input wire lrclk,           // I2S left-right clock
    input wire din,             // I2S serial data in
    input wire [1:0] btn,       // Push buttons
    output wire [3:0] led,      // LEDs for mode, clock/status, and dither indication
    inout  wire i2c_scl,        // I2C SCL (input only; no clock stretching)
    inout  wire i2c_sda,        // I2C SDA (open-drain)
    output wire led0_b,         // RGB LED blue channel — blinks on each ASRC adjust
    output wire ext_clk1_enable,// Enable external clock 1
    output wire ext_clk2_enable,// Enable external clock 2
    input wire ext_clk1,        // External clock 1 input
    input wire ext_clk2         // External clock 2 input
);


parameter I2S_WORDLENGTH = 32;
parameter MODULATOR_WORDLENGTH = 32;
`include "dsm_coeffs.vh"        // DSM loop filter coefficients
parameter MODULATOR_ORDER = DSM_ORDER; // Get order from coefficient file

// Modulator update-rate divider. The 1-bit loop and the output pin
// advance once every MODULATOR_RATE_DIV sclks. sclk is now one of
// the two external audio oscillators (22.5792/24.576 MHz) instead of
// the old 54 MHz fabric mclk, so =2 lands close to the previous
// ~13.5 MHz modulation rate that bench testing preferred (~11.3/
// 12.3 MHz here). FIRST-PASS ESTIMATE — re-run the divider sweep
// bench experiment for the new sclk frequencies before trusting this.
// The IOB output flops still clock on sclk, preserving matched +/-
// skew.
parameter integer MODULATOR_RATE_DIV = 2;
// Modulator input (STF) gain relative to the synthesised b1, in percent.
// The synthesised b1 maps digital full scale to 0.5 of the output swing;
// 130 maps it to 0.65 (+2.3 dB output level and SNR against noise that
// does not scale with the signal: jitter, rail noise, ISI). The model
// stays stable at full-scale DC, 20 Hz-20 kHz sines and a full-scale
// square wave at 130 %, and fails at 160 %. 100 restores the old level.
parameter integer MODULATOR_STF_GAIN_PCT = 130;
localparam signed [DSM_COEFF_W-1:0] MODULATOR_B1 =
    (DSM_B[0] * MODULATOR_STF_GAIN_PCT + 50) / 100;
// Mute/reset the I2S audio path if LRCLK disappears. Without this,
// rate_manager can remain in its last locked state forever because
// rate_detect only produces updates on LRCLK edges.
parameter integer I2S_CLOCK_TIMEOUT_MS = 50;

// ── Master clock (mclk) parameters ────────────────────────────
// mclk is the 54 MHz MMCM output; it now only runs housekeeping
// (buttons, rate_detect, rate_manager, LEDs). See `sclk_bridge`
// below for how the sample pipeline's own clock (sclk) is selected
// from the two external audio oscillators.
localparam integer MCLK_HZ          = 54_000_000;

// ── Sample pipeline (sclk) parameters ─────────────────────────
// sclk is whichever external oscillator is currently selected:
// ext_clk1 = 22.5792 MHz (44.1 kHz family), ext_clk2 = 24.576 MHz
// (48 kHz family) — both exactly 512 x their nominal audio rate.
// Unlike the old single-mclk design these ratios are now exact,
// family-independent constants rather than per-rate computed values:
//   SAMPLE_DIV   = sclk / Fs_nominal = 512 (both families)
//   ASRC_OUT_DIV = 64  -> Fs_out = sclk/64 = 8 x Fs_nominal (exact)
//   STEP_NOMINAL = round(2^32 x Fs_in/Fs_out) = round(2^32/8)
// SCLK_HZ_NOM sizes approximate housekeeping counters and sets the
// DDS reference frequency for the 44.1 kHz oscillator family.
localparam integer SCLK_HZ_NOM       = 22_579_200;
localparam integer ASRC_OUT_DIV      = 64;
// ASRC ring-buffer setpoint (samples): middle of the safe range [1, 177]
// for TAPS=80 in a 256-deep ring. Also scales the FIFO_FULLNESS register.
localparam integer ASRC_SAMP_SETPOINT = 89;
localparam integer SAMPLE_DIV        = 512;
localparam [31:0]  STEP_NOMINAL_ASRC = 32'h2000_0000;  // round(2^32/8)

// ── Mode selector: btn[0] cycles through four signal sources ──
// Mode 0 = I2S, Mode 1 = direct DDS 1 kHz test tone,
// Mode 2 = DDS tone through the ASRC (diagnostic), Mode 3 = Off (0V)
localparam MODE_I2S       = 2'd0;
localparam MODE_DDS       = 2'd1;
localparam MODE_DDS_ASRC  = 2'd2;
localparam MODE_OFF       = 2'd3;
localparam NUM_MODES = 4;

// I2S signals
wire signed [I2S_WORDLENGTH-1:0] i2s_left;
wire signed [I2S_WORDLENGTH-1:0] i2s_right;
wire left_valid;
wire right_valid;

// ── Clock ────────────────────────────────────────────────────────
// mclk: 54 MHz from the onboard MMCM, drives housekeeping only
// (buttons, rate_detect, rate_manager, LEDs).
wire mclk;
wire mclk_locked;

// ── Pipeline (sample-domain) clock ──────────────────────────────
// sclk is selected between the two external audio-family
// oscillators by `sclk_bridge`/`external_clock`, based on the rate
// detected on mclk. The ENTIRE sample pipeline (I2S receiver, ASRC,
// DAC/DSM, output pads) runs on sclk so there is no continuous
// sample-data clock crossing — only the rare, debounced family-
// change event crosses domains (see sclk_bridge.v).
wire        sclk;
wire        prst;         // pipeline reset (sclk domain), incl. clock-switch settle
wire        family_sclk;  // 0 = 44.1k family (ext_clk1), 1 = 48k family (ext_clk2)
wire        clk_sel;      // to external_clock mux (mclk domain)
// Hold everything in reset until the PLL locks and the clock is
// stable. Without this, the DAC/FIR run on a glitching clock during
// PLL startup and accumulate corrupt state they never recover from.
wire rst = ~mclk_locked;

// Forward declarations for rate_manager outputs — referenced by LED
// and debug assigns earlier in the file than the rate_manager
// instantiation itself.
wire        rm_asrc_rst;
wire        rm_mute;
wire        rm_rate_locked;
wire [1:0]  rm_rate_code;
wire signed [31:0] dds_data;
reg         test_valid;
// Forward decl: 1-cycle pulse on each accepted I2S left sample.
// Defined later (= left_valid); referenced by the debug-pin block
// above the i2s instantiation.
wire        i2s_left_accept;
// Forward decl: 1-mclk pulse on lrclk rising edge from the I2S receiver's
// internal synchronizer; referenced by the frame-integrity probe below.
wire        lrclk_pos_edge_w;
// Forward decl: I2C control-register (0x03) write pulse + data,
// referenced by the mode/dither_en housekeeping block below but
// driven by the registers instance further down.
wire        i2c_reg3_wr;
wire [7:0]  i2c_reg3_wdata;
wire [7:0]  volume_target;
wire        volume_update_toggle;
wire signed [15:0] isi_comp_l_mclk;
wire signed [15:0] isi_comp_r_mclk;
wire        isi_update_toggle;
wire [1:0]  chan_silence_mclk;

// ASRC diagnostics consumed by the control/status interface.
wire signed [31:0] asrc_dbg_step_adj;
wire [15:0]        asrc_dbg_servo_fifo_count;
wire [15:0] asrc_samp_avail_l;

// Explicit input buffer. The MMCM IP is configured with "No buffer"
// on its input, so we instantiate the IBUF here.
wire clk_ibuf;
IBUF clk_ibuf_inst (.I(clk), .O(clk_ibuf));

// ── Button debounce and mode cycling ──
wire btn0_db;
wire btn1_db;
debounce #(
    .CLK_FREQ(MCLK_HZ)
) btn0_debounce (
    .clk(mclk),
    .rst(rst),
    .btn_in(btn[0]),
    .btn_out(btn0_db)
);

debounce #(
    .CLK_FREQ(MCLK_HZ)
) btn1_debounce (
    .clk(mclk),
    .rst(rst),
    .btn_in(btn[1]),
    .btn_out(btn1_db)
);

reg btn0_prev = 0;
reg btn1_prev = 0;
reg [1:0] mode = MODE_I2S;
reg dither_en = 1'b1;
// New I2C-only control-register bits (0x03 bits 2/3/4). No physical
// button drives these, so they only ever change on an I2C write.
reg bypass_interp_ctrl = 1'b0;   // bit2: bypass ASRC and interpolation in I2S mode
reg output_mute_ctrl   = 1'b0;   // bit3: force output pins low
reg input_mute_ctrl    = 1'b0;   // bit4: force I2S input data to zero
reg [1:0] input_atten_ctrl = 2'd0; // bits6:5: pre-ASRC attenuation, 0/1/2/3.2 dB
reg input_atten_toggle = 1'b0;   // flips on each write so sclk can capture bits 6:5 as a bus
reg rz_ctrl            = 1'b0;   // bit7: return-to-zero output coding (diagnostic)
reg rst_q              = 1'b1;   // rst delayed one mclk
always @(posedge mclk) rst_q <= rst;
always @(posedge mclk) begin
    if (rst) begin
        btn0_prev          <= 0;
        btn1_prev          <= 0;
        mode               <= MODE_I2S;
        dither_en          <= 1'b1;
        bypass_interp_ctrl <= 1'b0;
        output_mute_ctrl   <= 1'b0;
        input_mute_ctrl    <= 1'b0;
        input_atten_ctrl   <= 2'd0;
        rz_ctrl            <= 1'b0;
    end else begin
        // One toggle after reset so the attenuator picks up the reset
        // value (0 dB). It used to flip every cycle during reset, which
        // left the parity, and so whether it was captured, to chance.
        if (rst_q)
            input_atten_toggle <= ~input_atten_toggle;
        btn0_prev <= btn0_db;
        btn1_prev <= btn1_db;
        // Rising edge of debounced button
        if (btn0_db && !btn0_prev) begin
            if (mode == NUM_MODES - 1)
                mode <= 0;
            else
                mode <= mode + 1;
        end
        if (btn1_db && !btn1_prev)
            dither_en <= ~dither_en;

        // I2C write to control register 0x03 — last-writer-wins against
        // the buttons for the bits they share (dither/mode).
        // Bit 1 reads back as (mode == MODE_DDS), so a read-modify-write
        // of other bits writes back 0 while in DC or OFF mode. Only act
        // on bit 1 when it differs from that readback: setting it selects
        // DDS, clearing it from DDS selects I2S, and otherwise the
        // button-selected mode (DC/OFF) is kept.
        if (i2c_reg3_wr) begin
            dither_en          <= i2c_reg3_wdata[0];
            if (i2c_reg3_wdata[1] != (mode == MODE_DDS))
                mode           <= i2c_reg3_wdata[1] ? MODE_DDS : MODE_I2S;
            bypass_interp_ctrl <= i2c_reg3_wdata[2];
            output_mute_ctrl   <= i2c_reg3_wdata[3];
            input_mute_ctrl    <= i2c_reg3_wdata[4];
            input_atten_ctrl   <= i2c_reg3_wdata[6:5];
            input_atten_toggle <= ~input_atten_toggle;
            rz_ctrl            <= i2c_reg3_wdata[7];
        end
    end
end

// LEDs: [1:0] = mode, [2] = mclk_locked, [3] = dither enabled.
assign led = {dither_en, mclk_locked, mode};

// mode crosses to sclk as a 2-bit bus. Synchronizing each bit on its
// own can show a value that was never set for one sclk (DDS 01 -> DC 10
// can pass through 00 = I2S or 11 = OFF), which would pulse the ASRC
// reset or the output mute. Instead, mode_mclk follows mode and flips
// mode_toggle whenever it changes; sclk copies mode_mclk once the toggle
// edge has come through a synchronizer, by which time the bus is stable.
// Mode changes come from debounced buttons or I2C writes, so they are
// always far apart compared with the few clocks this takes.
reg [1:0] mode_mclk   = MODE_I2S;
reg       mode_toggle = 1'b0;
always @(posedge mclk) begin
    if (mode != mode_mclk) begin
        mode_mclk   <= mode;
        mode_toggle <= ~mode_toggle;
    end
end
(* ASYNC_REG = "TRUE" *) reg [2:0] mode_toggle_sync = 3'b000;
reg [1:0] mode_sclk_r = MODE_I2S;
always @(posedge sclk) begin
    mode_toggle_sync <= {mode_toggle_sync[1:0], mode_toggle};
    if (mode_toggle_sync[2] != mode_toggle_sync[1])
        mode_sclk_r <= mode_mclk;
end
wire [1:0] mode_sclk = mode_sclk_r;

// dither_en is a single bit, so a plain 2-FF synchronizer is enough.

(* ASYNC_REG = "TRUE" *) reg dither_en_sync = 1'b1, dither_en_sclk_r = 1'b1;
always @(posedge sclk) begin
    dither_en_sync   <= dither_en;
    dither_en_sclk_r <= dither_en_sync;
end
wire dither_en_sclk = dither_en_sclk_r;

// Single-bit control levels from mclk: 2-FF synchronizers.
(* ASYNC_REG = "TRUE" *) reg output_mute_sync = 1'b0, output_mute_sclk_r = 1'b0;
always @(posedge sclk) begin
    output_mute_sync   <= output_mute_ctrl;
    output_mute_sclk_r <= output_mute_sync;
end
wire output_mute_sclk = output_mute_sclk_r;

(* ASYNC_REG = "TRUE" *) reg input_mute_sync = 1'b0, input_mute_sclk_r = 1'b0;
always @(posedge sclk) begin
    input_mute_sync   <= input_mute_ctrl;
    input_mute_sclk_r <= input_mute_sync;
end
wire input_mute_sclk = input_mute_sclk_r;

(* ASYNC_REG = "TRUE" *) reg rz_sync = 1'b0, rz_sclk_r = 1'b0;
always @(posedge sclk) begin
    rz_sync   <= rz_ctrl;
    rz_sclk_r <= rz_sync;
end
wire rz_sclk = rz_sclk_r;

// Debug pins.
//   debug1 = stretched ASRC servo-adjust pulse.
//   debug2 = constant LOW; clock output disabled to reduce RF coupling.
//   debug3 = frame_size_anomaly     — stretched 5 ms HIGH whenever the
//                                     bclk-edge count between two
//                                     successive lrclk rising edges is
//                                     not equal to BCLK_PER_FRAME (set
//                                     to 64 for 32-bit-per-channel I2S
//                                     with 64-bit frames; the receiver
//                                     auto-learns the size on first frame).
//                                     Pulses HIGH ⇒ I2S framing is
//                                     intermittently broken (bclk or
//                                     lrclk glitching).
//   debug4 = i2s_zero_word          — pulses on each accepted sample whose
//                                     upper 24 bits are all-zero or all-
//                                     ones (true zero or near-zero).
// ── Frame-integrity probe ────────────────────────────────────────
// Runs on sclk (same domain as i2s_inst now). Use the same edge
// pulses i2s.v consumes. We want bclk_pos_edge and lrclk_pos_edge as
// 1-cycle sclk-synchronous pulses; flop_sync inside i2s.v exposes
// lrclk_pos_edge already (lrclk_pos_edge_w). For bclk edge counts we
// re-synchronize bclk locally so we don't have to thread an extra
// port through i2s.v.
reg bclk_s1 = 1'b0, bclk_s2 = 1'b0, bclk_s3 = 1'b0;
always @(posedge sclk) begin
    bclk_s1 <= bclk;
    bclk_s2 <= bclk_s1;
    bclk_s3 <= bclk_s2;
end
wire bclk_rise_local = bclk_s2 & ~bclk_s3;

reg [7:0] bclk_in_frame  = 8'd0;
reg [7:0] frame_len_ref  = 8'd0;     // latched on first observed frame
reg       frame_ref_set  = 1'b0;
reg       anomaly_pulse  = 1'b0;
always @(posedge sclk) begin
    if (prst) begin
        bclk_in_frame  <= 8'd0;
        frame_len_ref  <= 8'd0;
        frame_ref_set  <= 1'b0;
        anomaly_pulse  <= 1'b0;
    end else begin
        anomaly_pulse <= 1'b0;
        if (lrclk_pos_edge_w) begin
            bclk_in_frame  <= 8'd0;
            if (!frame_ref_set && bclk_in_frame != 8'd0) begin
                frame_len_ref <= bclk_in_frame;
                frame_ref_set <= 1'b1;
            end else if (frame_ref_set && bclk_in_frame != frame_len_ref) begin
                anomaly_pulse <= 1'b1;
            end
        end else if (bclk_rise_local) begin
            bclk_in_frame <= bclk_in_frame + 1'b1;
        end
    end
end

// 5 ms stretch on anomaly_pulse so the scope can see it.
reg [19:0] anom_stretch = 20'd0;
localparam integer ANOM_PULSE = SCLK_HZ_NOM / 200;
always @(posedge sclk) begin
    if (prst) anom_stretch <= 20'd0;
    else if (anomaly_pulse) anom_stretch <= ANOM_PULSE;
    else if (anom_stretch != 20'd0) anom_stretch <= anom_stretch - 1'b1;
end
assign debug3 = (anom_stretch != 20'd0);

assign debug4 = i2s_left_accept &&
                (i2s_left[I2S_WORDLENGTH-1 -: 24] == 24'd0 ||
                 i2s_left[I2S_WORDLENGTH-1 -: 24] == 24'hFFFFFF);

// ── Housekeeping clock (mclk) ───────────────────────────────────
// 12 MHz crystal → MMCM → 54 MHz. The MMCM's dynamic phase-shift port
// is unused (psen tied low).
clock main_clock (
    .mclk(mclk),                // output mclk (54 MHz)
    .reset(1'b0),               // PLL starts freely; rst is derived from locked
    .locked(mclk_locked),       // output locked
    .clk_in1(clk_ibuf),         // input ref clock (shared IBUFG output)
    .psclk(mclk),               // PS port clocked by mclk
    .psen(1'b0),                // ASRC handles rate matching, no PS pulses
    .psincdec(1'b0),
    .psdone()
);

// -- External clock ----
external_clock ext_clk_inst (
    .ext_clk1_in(ext_clk1),
    .ext_clk2_in(ext_clk2),
    .ext_clk1_enable(ext_clk1_enable),
    .ext_clk2_enable(ext_clk2_enable),
    .clk_sel(clk_sel),
    .clk_out(sclk)
);

// ── I2S input ────────────────────────────────────────────────────
// Runs on sclk (the selected external audio-family clock). The
// receiver supplies the fractional ASRC, or the DAC directly when
// bypass is selected. Nothing downstream ever stalls (the ASRC has
// its own ring buffer), so both ready inputs are tied high and each
// valid is a 1-cycle pulse.
i2s #(
    .WORDLENGTH(I2S_WORDLENGTH)
) i2s_inst (
    .clk(sclk),
    .rst(prst),
    .bclk(bclk),
    .lrclk(lrclk),
    .din(din),
    .out_left(i2s_left),
    .out_right(i2s_right),
    .input_active(),
    .left_valid(left_valid),
    .right_valid(right_valid),
    .left_ready(1'b1),
    .right_ready(1'b1),
    .lrclk_pos_edge(lrclk_pos_edge_w)
);

// 1-cycle "sample accepted" pulses (ready is always high).
assign i2s_left_accept  = left_valid;
wire   i2s_right_accept = right_valid;

// ── Rate detection & management (mclk domain, housekeeping) ────
// rate_detect needs its own tap on the raw lrclk pin, independent
// of i2s_inst's synchronizer: i2s_inst now runs on sclk, whichever
// external clock is currently selected — not necessarily the right
// one until rate_detect/rate_manager have classified the incoming
// rate. rate_detect averages mclk cycles over WINDOW_SIZE lrclk
// periods (~5.8 ms @ 44.1 kHz) and emits `rate_valid` + `period`.
// rate_manager classifies into 32k/44.1k/48k, debounces, and drives
// `rate_code`, which `sclk_bridge` turns into the external-clock
// family select.
wire rate_lrclk_pos_edge;
flop_sync rate_lrclk_sync (
    .clk(mclk),
    .rst(rst),
    .in(lrclk),
    .out(),
    .neg_edge(),
    .pos_edge(rate_lrclk_pos_edge)
);

wire        rd_valid;
wire [15:0] rd_period;

rate_detect #(
    .WINDOW_SIZE(256)
) rate_det (
    .clk           (mclk),
    .rst           (rst),
    .lrclk_pos_edge(rate_lrclk_pos_edge),
    .dvalid        (1'b1),
    .rate_valid    (rd_valid),
    .window_period (),
    .period        (rd_period)
);

rate_manager #(
    .MCLK_HZ         (MCLK_HZ),
    .MATCHES_REQUIRED(3),
    .SETTLE_MS       (250)
) rate_mgr (
    .clk         (mclk),
    .rst         (rst),
    .rate_valid  (rd_valid),
    .period      (rd_period),
    .asrc_rst    (rm_asrc_rst),
    .mute        (rm_mute),
    .rate_locked (rm_rate_locked),
    .unsupported (),
    .rate_code   (rm_rate_code)
);

// sclk_bridge: the sole clock-domain-crossing point between mclk
// (housekeeping) and sclk (sample pipeline) — see sclk_bridge.v.
sclk_bridge #(
    .SETTLE_CYCLES(MCLK_HZ / 1000)   // ~1 ms @ mclk
) sclk_bridge_inst (
    .sys_clk    (mclk),
    .sys_rst    (rst),
    .rate_code  (rm_rate_code),
    .clk_sel    (clk_sel),
    .sclk       (sclk),
    .pipe_rst   (prst),
    .family_sel (family_sclk)
);

// rm_mute / rm_asrc_rst are computed on mclk and only change on
// debounced (ms-scale) rate-lock transitions, so a 2-FF sync per
// bit into sclk is sufficient.
(* ASYNC_REG = "TRUE" *) reg [1:0] rm_mute_sync = 2'b11;
always @(posedge sclk) rm_mute_sync <= {rm_mute_sync[0], rm_mute};
wire rm_mute_sclk = rm_mute_sync[1];

(* ASYNC_REG = "TRUE" *) reg [1:0] rm_asrc_rst_sync = 2'b11;
always @(posedge sclk) rm_asrc_rst_sync <= {rm_asrc_rst_sync[0], rm_asrc_rst};
wire rm_asrc_rst_sclk = rm_asrc_rst_sync[1];

// sclk-domain mode decode (mode_sclk is the synchronized copy of the
// button-driven `mode` register).
wire        i2s_mode      = (mode_sclk == MODE_I2S);
wire        dds_asrc_mode = (mode_sclk == MODE_DDS_ASRC);

// CTRL bit 2 selects raw I2S samples instead of the ASRC and halfbands.
// Synchronize the mclk-domain control to the sample clock.
(* ASYNC_REG = "TRUE" *) reg [1:0] bypass_sync = 2'b00;
always @(posedge sclk) bypass_sync <= {bypass_sync[0], bypass_interp_ctrl};
wire bypass_s = bypass_sync[1];
wire bypass_active = i2s_mode & bypass_s;

localparam integer I2S_CLOCK_TIMEOUT_CYCLES = (SCLK_HZ_NOM / 1000) * I2S_CLOCK_TIMEOUT_MS;
localparam integer I2S_CLOCK_TIMEOUT_W      = $clog2(I2S_CLOCK_TIMEOUT_CYCLES + 1);
reg [I2S_CLOCK_TIMEOUT_W-1:0] i2s_clock_timeout_cnt = I2S_CLOCK_TIMEOUT_CYCLES;

always @(posedge sclk) begin
    if (prst) begin
        i2s_clock_timeout_cnt <= I2S_CLOCK_TIMEOUT_CYCLES;
    end else if (lrclk_pos_edge_w) begin
        i2s_clock_timeout_cnt <= {I2S_CLOCK_TIMEOUT_W{1'b0}};
    end else if (i2s_clock_timeout_cnt < I2S_CLOCK_TIMEOUT_CYCLES) begin
        i2s_clock_timeout_cnt <= i2s_clock_timeout_cnt + 1'b1;
    end
end

wire i2s_clock_alive = (i2s_clock_timeout_cnt < I2S_CLOCK_TIMEOUT_CYCLES);

// Hold the ASRC in reset whenever it is not in use (direct DDS / OFF modes).
// The I2S receiver keeps writing its ring buffer in those modes, so without
// this the buffer fill is far off the setpoint on return to I2S.
wire        asrc_rst_in   = prst | ~(i2s_mode | dds_asrc_mode) |
                            (i2s_mode & (rm_asrc_rst_sclk | ~i2s_clock_alive));
// Bypass mode skips the rate-manager's 250 ms settle mute so audio comes
// through immediately, but still mutes while the rate is unlocked or
// unplayable (rm_asrc_rst is high for the whole UNLOCKED state).
wire        audio_mute    = i2s_mode ?
    ((bypass_s ? rm_asrc_rst_sclk : rm_mute_sclk) | ~i2s_clock_alive) : 1'b0;

// ── Digital ASRC (fractional-phase) ──────────────────────────────
// `asrc` owns its input ring buffers, polyphase filter banks, MAC
// engines and a PI servo on ring-buffer depth, followed by three
// halfband ×2 stages. It emits stereo at 64 x Fs_nominal on the sclk
// grid. The output mux can select raw I2S samples instead.
// Both families give the same Fs_in/Fs_out ratio (SAMPLE_DIV=512,
// ASRC_OUT_DIV=64 -> 1/8 exactly), so one STEP_NOMINAL_ASRC constant
// serves every mode and family.
wire signed [I2S_WORDLENGTH-1:0] dac_in_left_paced;
wire signed [I2S_WORDLENGTH-1:0] dac_in_right_paced;
wire dac_dv_left;
wire dac_dv_right;
wire asrc_adjust;
wire signed [15:0] asrc_dbg_error;
wire [15:0]        asrc_samp_avail_r;

wire signed [I2S_WORDLENGTH-1:0] i2s_left_for_asrc  =
    input_mute_sclk ? {I2S_WORDLENGTH{1'b0}} : i2s_left;
wire signed [I2S_WORDLENGTH-1:0] i2s_right_for_asrc =
    input_mute_sclk ? {I2S_WORDLENGTH{1'b0}} : i2s_right;

wire signed [I2S_WORDLENGTH-1:0] asrc_left_pre_atten =
    dds_asrc_mode ? dds_data : i2s_left_for_asrc;
wire signed [I2S_WORDLENGTH-1:0] asrc_right_pre_atten =
    dds_asrc_mode ? dds_data : i2s_right_for_asrc;

// CTRL bits 6:5 headroom attenuation ahead of the ASRC and halfband
// interpolators, so inter-sample overshoot has room before the filter clamps.
// Applies to I2S and the DDS-through-ASRC diagnostic; bypass/direct-DDS paths
// do not pass through the filters and are not attenuated.
wire signed [I2S_WORDLENGTH-1:0] asrc_left_in;
wire signed [I2S_WORDLENGTH-1:0] asrc_right_in;
input_attenuator #(
    .WIDTH(I2S_WORDLENGTH)
) input_atten_inst (
    .clk                      (sclk),
    .rst                      (prst),
    .atten_async              (input_atten_ctrl),
    .atten_update_toggle_async(input_atten_toggle),
    .in_left                  (asrc_left_pre_atten),
    .in_right                 (asrc_right_pre_atten),
    .out_left                 (asrc_left_in),
    .out_right                (asrc_right_in),
    .atten                    ()
);
wire asrc_left_valid  = dds_asrc_mode ? test_valid : i2s_left_accept;
wire asrc_right_valid = dds_asrc_mode ? test_valid : i2s_right_accept;

// Run the ASRC for the normal I2S path and the internal DDS-through-ASRC diagnostic.
wire asrc_enable = i2s_mode | dds_asrc_mode;

asrc #(
    .WIDTH          (I2S_WORDLENGTH),
    .COEFF_W        (18),
    .PHASES         (256),
    .TAPS           (80),                          // flat to 20 kHz at 44.1k, ~104 dB image rejection
    .COEFF_FILE     ("frac_asrc.mem"),
    .MCLK_HZ        (SCLK_HZ_NOM),
    .OUT_DIV        (ASRC_OUT_DIV),
    .SAMP_SETPOINT  (ASRC_SAMP_SETPOINT),          // mid-safe-range. Buffer is 256 deep but the FIR
                                                   // reads samples [C-79, C], so safe range is
                                                   // samp_avail in [1, 177]. Setpoint=89 leaves ~88 samples
                                                   // of slack on either side for crystal drift before
                                                   // hitting a rail.
    .SERVO_UPDATE_HZ(100),                         // PI loop, slew-limited; see frac_servo.v header
    .SERVO_ENABLE   (1),
    .STEP_NOMINAL   (STEP_NOMINAL_ASRC)
) asrc_inst (
    .clk                 (sclk),
    .rst                 (asrc_rst_in),
    .enable              (asrc_enable),
    .step_nominal_in     (STEP_NOMINAL_ASRC),

    .i2s_left            (asrc_left_in),
    .i2s_right           (asrc_right_in),
    .left_valid          (asrc_left_valid),
    .right_valid         (asrc_right_valid),

    .dac_left            (dac_in_left_paced),
    .dac_right           (dac_in_right_paced),
    .dac_dv_left         (dac_dv_left),
    .dac_dv_right        (dac_dv_right),

    .dbg_samples_avail_l (asrc_samp_avail_l),
    .dbg_samples_avail_r (asrc_samp_avail_r),
    .in_consumed         (),
    .dbg_step            (),
    .dbg_servo_error     (asrc_dbg_error),
    .dbg_servo_step_adj  (asrc_dbg_step_adj),
    .dbg_servo_fifo_count (asrc_dbg_servo_fifo_count),
    .adjust              (asrc_adjust)
);

// Blue LED: stretched pulse whenever the servo's smoothed step moves
// by 1024 LSB (see frac_servo `adjust`); the mono_ff stretches it to
// 50 ms so it's visible. With the servo settled the LED stays dark;
// it glows while the step is slewing.
wire led0_b_pulse;
mono_ff #(
    .FCLK     (SCLK_HZ_NOM),
    .DELAY_MS (50),
    .RESETTABLE(0)
) blue_led_stretch (
    .clk (sclk),
    .rst (prst),
    .d   (asrc_adjust),
    .q   (led0_b_pulse)
);
assign led0_b = ~led0_b_pulse;
assign debug1 = led0_b_pulse;
assign debug2 = 1'b0;

// ── Internal DDS test tone (1 kHz sine) ──
// dds.v outputs a 26-bit two's-complement sine in tdata[25:0] with
// [31:26] zero (the old DDS Compiler IP packing). Left-shift by 6 so
// the 26-bit sine fills the full 32-bit range the DAC expects.
wire [31:0] dds_raw;
wire        dds_valid;

dds #(
    .ACLK_HZ(SCLK_HZ_NOM),
    .ACLK_HZ_48(24_576_000)
) test_signal (
    .aclk(sclk),
    .family_48(family_sclk),
    .m_axis_data_tvalid(dds_valid),
    .m_axis_data_tdata(dds_raw)
);

// Sign-extend and left-shift by 6 for a 90% peak-FS tone.
// Peak ≈ ±1932722176 (−0.915 dBFS), leaving 10% headroom below full scale.
assign dds_data = $signed({{6{dds_raw[25]}}, dds_raw[25:0]}) <<< 6;

// Sample-rate divider: ~Fs_nominal tick from sclk. SAMPLE_DIV=512 is
// exact for both families (sclk = 512 x Fs_nominal).
// test_valid is a 1-cycle pulse per sample.
reg [$clog2(SAMPLE_DIV)-1:0] sample_cnt = 0;
initial test_valid = 0;

always @(posedge sclk) begin
    if (prst) begin
        sample_cnt <= 0;
        test_valid <= 0;
    end else begin
        test_valid <= 0;
        if (sample_cnt == SAMPLE_DIV - 1) begin
            sample_cnt <= 0;
            test_valid <= 1;
        end else begin
            sample_cnt <= sample_cnt + 1;
        end
    end
end

// ── Source mux for the modes that skip the ASRC (direct DDS, OFF) ──
// The I2S, bypass and DDS-through-ASRC paths are picked in the DAC
// input mux further down.
reg signed [I2S_WORDLENGTH-1:0] src_left;
reg signed [I2S_WORDLENGTH-1:0] src_right;
reg src_valid_left;
reg src_valid_right;

always @(*) begin
    case (mode_sclk)
        MODE_DDS: begin
            src_left       = dds_data;
            src_right      = dds_data;
            src_valid_left  = dds_valid;
            src_valid_right = dds_valid;
        end
        default: begin
            src_left        = {I2S_WORDLENGTH{1'b0}};
            src_right       = {I2S_WORDLENGTH{1'b0}};
            src_valid_left  = 1'b0;
            src_valid_right = 1'b0;
        end
    endcase
end


// ── I2C control/status interface ────────────────────────────────
// The I2C pins are top-level ports; register map and status synchronization
// live in registers.v.

registers #(
    .SCLK_HZ_NOM(SCLK_HZ_NOM),
    .FIFO_SETPOINT(ASRC_SAMP_SETPOINT)
) registers_inst (
    .mclk             (mclk),
    .rst              (rst),
    .sclk             (sclk),
    .prst             (prst),
    .family_sclk      (family_sclk),
    .lrclk_pos_edge   (lrclk_pos_edge_w),
    .input_left       (i2s_left),
    .input_right      (i2s_right),
    .input_left_valid (i2s_left_accept),
    .input_right_valid(i2s_right_accept),
    .rate_locked      (rm_rate_locked),
    .rate_code        (rm_rate_code),
    .asrc_enable      (asrc_enable),
    .asrc_samp_avail_l(asrc_samp_avail_l),
    .asrc_samp_avail_r(asrc_samp_avail_r),
    .dither_en        (dither_en),
    .mode             (mode),
    .bypass_interp_ctrl(bypass_interp_ctrl),
    .output_mute_ctrl (output_mute_ctrl),
    .input_mute_ctrl  (input_mute_ctrl),
    .input_atten_ctrl (input_atten_ctrl),
    .rz_ctrl          (rz_ctrl),
    .servo_error       (asrc_dbg_error),
    .servo_step_adj   (asrc_dbg_step_adj),
    .servo_fifo_count (asrc_dbg_servo_fifo_count),
    .i2c_scl          (i2c_scl),
    .i2c_sda          (i2c_sda),
    .i2c_reg3_wr      (i2c_reg3_wr),
    .i2c_reg3_wdata   (i2c_reg3_wdata),
    .volume_target    (volume_target),
    .volume_update_toggle(volume_update_toggle),
    .isi_comp_l       (isi_comp_l_mclk),
    .isi_comp_r       (isi_comp_r_mclk),
    .isi_update_toggle(isi_update_toggle),
    .chan_silence     (chan_silence_mclk)
);

// TEST register bits (static diagnostic levels): a plain 2-FF synchronizer
// per bit is enough, the two bits are independent.
(* ASYNC_REG = "TRUE" *) reg [1:0] chan_silence_meta = 2'b00, chan_silence_sclk = 2'b00;
always @(posedge sclk) begin
    chan_silence_meta <= chan_silence_mclk;
    chan_silence_sclk <= chan_silence_meta;
end

// ISI compensation coefficients cross to sclk as 16-bit buses: the mclk
// registers only change with isi_update_toggle, so sclk copies them once
// the synchronized toggle shows a change (same scheme as mode).
(* ASYNC_REG = "TRUE" *) reg [2:0] isi_toggle_sync = 3'b000;
reg signed [15:0] isi_comp_l_sclk = 16'sd0;
reg signed [15:0] isi_comp_r_sclk = 16'sd0;
always @(posedge sclk) begin
    isi_toggle_sync <= {isi_toggle_sync[1:0], isi_update_toggle};
    if (isi_toggle_sync[2] != isi_toggle_sync[1]) begin
        isi_comp_l_sclk <= isi_comp_l_mclk;
        isi_comp_r_sclk <= isi_comp_r_mclk;
    end
end


wire [31:0] dither1_raw;
wire [31:0] dither2_raw;

random #(
    .SEED1(64'hcafebabe01234567),
    .SEED2(64'hdeadbeef89abcdef)
) rng1 (
    .clk(sclk),
    .rst(prst),
    .dout(dither1_raw)
);

random #(
    .SEED1(64'h0f1e2d3c4b5a6978),
    .SEED2(64'h87654321fedcba98)
) rng2 (
    .clk(sclk),
    .rst(prst),
    .dout(dither2_raw)
);

wire [31:0] dither1 = dither_en_sclk ? dither1_raw : 32'd0;
wire [31:0] dither2 = dither_en_sclk ? dither2_raw : 32'd0;

// The right channel has its own dither generators. With shared dither and
// the same input (DDS tone, mono material) both modulators produced the
// identical bitstream, which hid any L/R coupling in the analog stage: it
// only appeared once the streams differed, e.g. as a beat tone whose
// frequency follows the L/R difference in ISI compensation. Independent
// dither makes a mono test show the same coupling noise as real stereo.
wire [31:0] dither3_raw;
wire [31:0] dither4_raw;

random #(
    .SEED1(64'h243f6a8885a308d3),
    .SEED2(64'h13198a2e03707344)
) rng3 (
    .clk(sclk),
    .rst(prst),
    .dout(dither3_raw)
);

random #(
    .SEED1(64'ha4093822299f31d0),
    .SEED2(64'h082efa98ec4e6c89)
) rng4 (
    .clk(sclk),
    .rst(prst),
    .dout(dither4_raw)
);

wire [31:0] dither3 = dither_en_sclk ? dither3_raw : 32'd0;
wire [31:0] dither4 = dither_en_sclk ? dither4_raw : 32'd0;


// The DAC itself
wire dac_raw_l;
wire dac_raw_r;
wire dac_load_l;
wire dac_load_r;

// DAC input/dvalid mux:
//   MODE_I2S, bypass=0  : ASRC output
//   MODE_I2S, bypass=1  : raw I2S samples (no resampling)
//   MODE_DDS_ASRC       : DDS through ASRC
//   MODE_DDS / MODE_OFF : the source mux directly
// (bypass_active already implies MODE_I2S; asrc_enable is I2S or DDS_ASRC.)
wire signed [I2S_WORDLENGTH-1:0] dac_din_left  =
    bypass_active ? i2s_left_for_asrc  :
    asrc_enable   ? dac_in_left_paced  :
                    src_left;
wire signed [I2S_WORDLENGTH-1:0] dac_din_right =
    bypass_active ? i2s_right_for_asrc :
    asrc_enable   ? dac_in_right_paced :
                    src_right;
wire dac_dvalid_l =
    bypass_active ? left_valid         :
    asrc_enable   ? dac_dv_left        :
                    src_valid_left;
wire dac_dvalid_r =
    bypass_active ? right_valid        :
    asrc_enable   ? dac_dv_right       :
                    src_valid_right;

wire signed [I2S_WORDLENGTH-1:0] volume_dout_left;
wire signed [I2S_WORDLENGTH-1:0] volume_dout_right;
wire volume_dvalid_left;
wire volume_dvalid_right;

volume_control #(
    .RAMP_CYCLES(SCLK_HZ_NOM / 2000)
) volume_inst (
    .clk                       (sclk),
    .rst                       (prst),
    .target_volume_async       (volume_target),
    .target_update_toggle_async(volume_update_toggle),
    .in_left                   (dac_din_left),
    .in_right                  (dac_din_right),
    .in_valid_left             (dac_dvalid_l),
    .in_valid_right            (dac_dvalid_r),
    .out_left                  (volume_dout_left),
    .out_right                 (volume_dout_right),
    .out_valid_left            (volume_dvalid_left),
    .out_valid_right           (volume_dvalid_right)
);

dac #(
    .WORDLENGTH(MODULATOR_WORDLENGTH),
    .ORDER(MODULATOR_ORDER),
    .COEFF_W(DSM_COEFF_W),
    .COEFF_FRAC(DSM_COEFF_FRAC),
    .N_G(DSM_N_G),
    .RATE_DIV(MODULATOR_RATE_DIV),
    .DSM_A(DSM_A),
    .DSM_C(DSM_C),
    .DSM_B1(MODULATOR_B1),
    .DSM_G(DSM_G)
) dac_left (
    .clk(sclk),
    .rst(prst),
    .din(chan_silence_sclk[0] ? {MODULATOR_WORDLENGTH{1'b0}} : volume_dout_left),
    .dvalid(volume_dvalid_left),
    .dither1(dither1),
    .dither2(dither2),
    .isi_comp(isi_comp_l_sclk),
    .dout(dac_raw_l),
    .bit_load(dac_load_l)
);


dac #(
    .WORDLENGTH(MODULATOR_WORDLENGTH),
    .ORDER(MODULATOR_ORDER),
    .COEFF_W(DSM_COEFF_W),
    .COEFF_FRAC(DSM_COEFF_FRAC),
    .N_G(DSM_N_G),
    .RATE_DIV(MODULATOR_RATE_DIV),
    .DSM_A(DSM_A),
    .DSM_C(DSM_C),
    .DSM_B1(MODULATOR_B1),
    .DSM_G(DSM_G)
) dac_right (
    .clk(sclk),
    .rst(prst),
    .din(chan_silence_sclk[1] ? {MODULATOR_WORDLENGTH{1'b0}} : volume_dout_right),
    .dvalid(volume_dvalid_right),
    .dither1(dither3),
    .dither2(dither4),
    .isi_comp(isi_comp_r_sclk),
    .dout(dac_raw_r),
    .bit_load(dac_load_r)
);

// Output registers for DAC — these get packed into IOB flip-flops
// via the IOB=TRUE constraint, ensuring + and − switch simultaneously.
//
// Each pad gets its own dedicated IOB flop, all clocked off the same
// sclk edge. The inversion happens BEFORE the flop on the (−) legs so
// the +/− pair has matched clock-to-out delay (sub-ps skew). 
(* IOB = "TRUE" *) reg dac_out_l_r       = 0;
(* IOB = "TRUE" *) reg dac_out_ln_r      = 0;
(* IOB = "TRUE" *) reg dac_out_r_r       = 0;
(* IOB = "TRUE" *) reg dac_out_rn_r      = 0;

// Return-to-zero diagnostic coding (CTRL bit 7). The pads show each new
// modulator bit one sclk after dac's bit_load edge, so with RATE_DIV=2 the
// cycle where bit_load is high is the second half of the displayed bit; drive
// both legs low then. Needs RATE_DIV >= 2 (RATE_DIV=1 has no spare cycle).
wire rz_zero_l = rz_sclk && (MODULATOR_RATE_DIV >= 2) && dac_load_l;
wire rz_zero_r = rz_sclk && (MODULATOR_RATE_DIV >= 2) && dac_load_r;

always @(posedge sclk) begin
    if (prst || mode_sclk == MODE_OFF || audio_mute || output_mute_sclk) begin
        dac_out_l_r       <= 1'b0;
        dac_out_ln_r      <= 1'b0;
        dac_out_r_r       <= 1'b0;
        dac_out_rn_r      <= 1'b0;
    end else begin
        dac_out_l_r       <= ~rz_zero_l &  dac_raw_l;
        dac_out_ln_r      <= ~rz_zero_l & ~dac_raw_l;
        dac_out_r_r       <= ~rz_zero_r &  dac_raw_r;
        dac_out_rn_r      <= ~rz_zero_r & ~dac_raw_r;
    end
end

assign dac_out_l       = dac_out_l_r;
assign dac_out_ln      = dac_out_ln_r;

assign dac_out_r  = dac_out_r_r;
assign dac_out_rn = dac_out_rn_r;

endmodule
