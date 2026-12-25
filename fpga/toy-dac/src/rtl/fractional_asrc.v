`timescale 1ns / 1ps
`default_nettype none

// Fractional-phase polyphase ASRC core (one audio channel).
//
// Interpolates an input sample stream onto an output grid whose rate is
// determined by an externally-supplied `out_strobe`. The fractional
// position between input samples is tracked by a 32-bit phase
// accumulator; on each output strobe the accumulator advances by a
// runtime `step` value. The integer carry-out of the accumulator
// indicates how many input samples have been consumed since the last
// strobe (<= 1 for the audio rates we care about).
//
// Polyphase filter
// ----------------
// The prototype is a linear-phase (symmetric) lowpass of PHASES*TAPS
// dense taps, so phase k is phase (PHASES-1-k) time-reversed. The ROM
// therefore stores only phases 0..PHASES/2-1 plus one sentinel row
// (phase 0 shifted by one tap, used as "phase PHASES" so idx+1 never
// wraps): ROWS = PHASES/2 + 1 rows. Phase p maps to
//   p <  PHASES/2 : row p,            not mirrored
//   p <  PHASES   : row PHASES-1-p,   mirrored (tap t -> TAPS-1-t)
//   p == PHASES   : row PHASES/2,     the sentinel, not mirrored
//
// Each ROM word is 2*COEFF_W wide and holds {tap HT+c, tap c} of one
// row (HT = TAPS/2), i.e. the "hi" and "lo" halves of the row side by
// side. Mirroring maps the lo half onto the hi half and vice versa, so
// a single word read at column c (or HT-1-c when mirrored) yields the
// coefficient for both MAC lanes; the lanes just swap halves when the
// phase is mirrored. Read as one true-dual-port BRAM: port A reads
// phase i, port B phase i+1. Loaded from COEFF_FILE via $readmemh.
//
// Phase accumulator decode (assumes PHASES = 256):
//   bits[31:24]  -> phase index `idx` (0..PHASES-1)
//   bits[23: 8]  -> blend factor alpha (Q0.16, 0..65535)
//   bits[ 7: 0]  -> ignored (sub-alpha)
//
// Per-tap blended coefficient (round-half-up):
//   c_k = c_a[k] + (((c_b[k] - c_a[k]) * alpha) + 2^15) >>> 16
//
// Alpha was widened from 8 to 16 bits to push polyphase image-spurs
// from ~-100 dBFS (set by 256x256 phase-grid quantisation) down
// below -130 dBFS. The half-LSB-up rounding term removes the
// signal-correlated truncation bias that the bare arithmetic shift
// would inject, which otherwise shows up as low-level harmonics.
//
// Pipeline (two MAC lanes, overlapped MACs)
// -----------------------------------------
// The output strobe comes every 64 sclk cycles, fewer than TAPS, so
// two lanes run in parallel: lane 0 walks taps 0..HT-1 and lane 1
// taps HT..TAPS-1, one tap each per cycle. Each tap pair flows through
// every stage, one cycle apart:
//
//   S1 (cyc k):     drive coeff/sample address registers for column k
//   S2 (cyc k+1):   BRAM/sample read in flight (registered)
//   S3 (cyc k+2):   coeff & sample words valid -> pick lane halves,
//                   compute coefficient differences
//   S4 (cyc k+3):   coefficient-lerp multiply (both lanes)
//   S5 (cyc k+4):   coefficient blend (both lanes)
//   S6 (cyc k+5):   sample multiply (both lanes)
//   S7 (cyc k+6):   accumulate both products (init on first column)
//   S8 (cyc k+7):   if last column, register data_out, assert dvalid_out
//
// Per-MAC latency = HT + 7 cycles (= 47 for TAPS=80). New MACs are
// launched every HT cycles at most, regardless of MAC tail in flight:
// at any cycle at most one MAC owns each pipeline stage. The wrapper
// must guarantee strobes arrive no closer than HT cycles apart; closer
// strobes are dropped.
//
// Sample ring buffer is SAMP_DEPTH deep (a power of two, 256). One
// TAPS-deep span is FIR history (samples_avail must stay
// <= SAMP_DEPTH-TAPS+1 to avoid stale reads); the rest is elasticity
// for the rate servo. The setpoint defaults to the middle of the safe
// range [1, SAMP_DEPTH-TAPS+1] (= 89 for TAPS=80), leaving 88 samples
// of slack in either direction. The ring is read at two addresses per
// cycle (one per lane); synthesis replicates it.

module fractional_asrc #(
    parameter integer DATA_W      = 32,
    parameter integer COEFF_W     = 24,
    parameter integer PHASES      = 256,
    parameter integer TAPS        = 80,     // must be even
    parameter         COEFF_FILE  = "frac_asrc.mem",
    parameter integer ACC_W       = 60,
    parameter integer OUT_SHIFT   = COEFF_W - 1,
    // Ring buffer depth (power of two) and the samples_avail level the
    // prime jump and the rail guard re-centre to. Keep SAMP_SETPOINT
    // equal to the wrapper's servo setpoint.
    parameter integer SAMP_DEPTH    = 256,
    parameter integer SAMP_SETPOINT = (SAMP_DEPTH - TAPS + 2) / 2
)(
    input  wire                       clk,
    input  wire                       rst,
    input  wire                       enable,

    input  wire signed [DATA_W-1:0]   sample_in,
    input  wire                       sample_valid,

    input  wire                       out_strobe,
    input  wire        [31:0]         step,

    output reg  signed [DATA_W-1:0]   data_out,
    output reg                        dvalid_out,

    output wire                       in_consumed,
    output wire        [31:0]         dbg_phase_acc,
    output wire        [$clog2(TAPS+1)-1:0] dbg_mac_cyc,
    // Unconsumed samples in the internal ring buffer
    // (samples_in_cnt - consumed_cnt). Exposed so an external servo
    // can regulate input-vs-output rate without needing a separate
    // FIFO-depth source.
    output wire        [15:0]         dbg_samples_avail
);

    initial begin
        data_out   = {DATA_W{1'b0}};
        dvalid_out = 1'b0;
    end

    // ----------------------------------------------------------------
    // Derived constants
    // ----------------------------------------------------------------
    localparam integer HT           = TAPS / 2;          // taps per lane
    localparam integer PHASE_W      = $clog2(PHASES);
    localparam integer COL_W        = (HT > 1) ? $clog2(HT) : 1;
    localparam integer SAMP_W       = $clog2(SAMP_DEPTH);
    // Prime-jump target for consumed_cnt: lands samples_avail at
    // SAMP_SETPOINT so the servo starts inside its deadband.
    localparam integer PRIME_CONSUMED = SAMP_DEPTH - SAMP_SETPOINT;
    localparam integer ROWS         = PHASES / 2 + 1;     // half bank + sentinel
    localparam integer ROW_W        = $clog2(ROWS);
    localparam integer COEFF_DEPTH  = ROWS * HT;
    localparam integer COEFF_AW     = $clog2(COEFF_DEPTH);
    localparam integer PROD_W       = COEFF_W + DATA_W;

    // ----------------------------------------------------------------
    // Coefficient ROM (true dual-port, $readmemh-loaded).
    // Word = {coeff for tap HT+c, coeff for tap c} of one stored row.
    // ----------------------------------------------------------------
    (* rom_style = "block" *) reg [2*COEFF_W-1:0] coeff_mem [0:COEFF_DEPTH-1];

    initial begin
        $readmemh(COEFF_FILE, coeff_mem);
    end

    reg  [COEFF_AW-1:0]    coeff_addr_a = {COEFF_AW{1'b0}};
    reg  [COEFF_AW-1:0]    coeff_addr_b = {COEFF_AW{1'b0}};
    reg  [2*COEFF_W-1:0]   coeff_a_q    = {(2*COEFF_W){1'b0}};
    reg  [2*COEFF_W-1:0]   coeff_b_q    = {(2*COEFF_W){1'b0}};

    always @(posedge clk) begin
        coeff_a_q <= coeff_mem[coeff_addr_a];
        coeff_b_q <= coeff_mem[coeff_addr_b];
    end

    // Phase p (0..PHASES) -> {mirrored, stored row}. See header.
    function automatic [ROW_W:0] phase_map (input [PHASE_W:0] p);
        integer r;
        begin
            if (p == PHASES)             r = PHASES / 2;      // sentinel
            else if (p >= PHASES / 2)    r = PHASES - 1 - p;  // mirrored
            else                         r = p;
            phase_map[ROW_W-1:0] = r[ROW_W-1:0];
            phase_map[ROW_W]     = (p != PHASES) && (p >= PHASES / 2);
        end
    endfunction

    // ROM address of column c of a mapped phase.
    function automatic [COEFF_AW-1:0] coeff_addr (input [ROW_W:0]  m,
                                                  input [COL_W-1:0] c);
        integer a;
        begin
            a = m[ROW_W-1:0] * HT + (m[ROW_W] ? (HT - 1 - c) : c);
            coeff_addr = a[COEFF_AW-1:0];
        end
    endfunction

    // ----------------------------------------------------------------
    // Sample ring buffer (SAMP_DEPTH deep)
    //
    // Two free-running counters track production vs. consumption:
    //   samples_in_cnt: total input samples written (incremented on
    //                   sample_valid).
    //   consumed_cnt:   total input samples whose left-phase boundary
    //                   the phase accumulator has crossed (incremented
    //                   by phase_carry).
    // The convolution origin is sample number `consumed_cnt` (the one
    // we just stepped onto), so the MAC's sample[0] address is
    // consumed_cnt[SAMP_W-1:0]. A MAC kickoff is gated by
    //   (samples_in_cnt - consumed_cnt) > 0  (the new origin sample
    //                                          has actually arrived)
    // && primed                               (the ring was filled once,
    //                                          see below)
    // ----------------------------------------------------------------
    // Keep the ring in block RAM: with 24-bit coefficients Vivado otherwise
    // picks distributed RAM, which costs ~800 LUTs on a nearly full device.
    (* ram_style = "block" *) reg signed [DATA_W-1:0] samp_mem [0:SAMP_DEPTH-1];
    reg [SAMP_W-1:0]        wptr            = {SAMP_W{1'b0}};
    reg [15:0]              samples_in_cnt  = 16'd0;
    reg [15:0]              consumed_cnt    = 16'd0;

    always @(posedge clk) begin
        if (rst) begin
            wptr           <= {SAMP_W{1'b0}};
            samples_in_cnt <= 16'd0;
        end else if (sample_valid) begin
            samp_mem[wptr] <= sample_in;
            wptr           <= wptr + 1'b1;
            samples_in_cnt <= samples_in_cnt + 1'b1;
        end
    end

    wire [15:0] samples_avail = samples_in_cnt - consumed_cnt;
    // Startup priming. samp_mem is not zeroed on reset, so we must
    // hold off MAC launches until the ring buffer is fully primed
    // AND the convolution origin sits far enough into the buffer
    // that the (TAPS-1) prior taps all read written slots, never
    // stale BRAM.
    //
    // Construction: keep consumed_cnt = 0 while filling; once
    // samples_in_cnt reaches SAMP_DEPTH, jump consumed_cnt forward to
    // PRIME_CONSUMED = SAMP_DEPTH - SAMP_SETPOINT in a single cycle
    // (sequencer below). After the jump samples_avail = SAMP_SETPOINT,
    // the servo's setpoint, so the servo starts inside its deadband
    // and audio comes up with no multi-second drain transient. The
    // first launch reads slots PRIME_CONSUMED down to
    // PRIME_CONSUMED-TAPS+1 (167..88 for TAPS=80), all written by the
    // prime.
    reg primed = 1'b0;
    wire        launch_ok     = primed && (samples_avail != 16'd0);

    // Rail guard. If the servo ever loses the race (a clock offset
    // beyond its range, a glitch on the input clock), samples_avail can
    // leave the safe range [1, SAMP_DEPTH-TAPS+1]. Above it the writer
    // overwrites FIR history the MAC is still reading, and far above it
    // the counters lap the ring and the output becomes garbage. At 0
    // the output stalls. Either way, jump consumed_cnt so samples_avail
    // is back at SAMP_SETPOINT: one short skip (overrun) or repeat
    // (underrun) of audio instead of continuous corruption. The history
    // the next MAC reads, [origin-TAPS+1, origin], is still in the ring.
    localparam integer AVAIL_MAX = SAMP_DEPTH - TAPS + 1;
    wire        mac_launch;
    wire        avail_off_rail = primed &&
        ((samples_avail == 16'd0) || (samples_avail > AVAIL_MAX[15:0]));

    // Two read addresses per cycle: lane 0 reads origin-c, lane 1
    // reads origin-HT-c.
    reg [SAMP_W-1:0]         samp_addr0 = {SAMP_W{1'b0}};
    reg [SAMP_W-1:0]         samp_addr1 = {SAMP_W{1'b0}};
    reg signed [DATA_W-1:0]  samp0_q    = {DATA_W{1'b0}};
    reg signed [DATA_W-1:0]  samp1_q    = {DATA_W{1'b0}};

    always @(posedge clk) begin
        samp0_q <= samp_mem[samp_addr0];
        samp1_q <= samp_mem[samp_addr1];
    end

    // ----------------------------------------------------------------
    // Phase accumulator
    // ----------------------------------------------------------------
    reg [31:0] phase_acc   = 32'd0;
    reg        phase_carry = 1'b0;

    wire [32:0] phase_next = {1'b0, phase_acc} + {1'b0, step};

    // Mapping of the phases the next launch uses (a = idx, b = idx+1).
    wire [PHASE_W:0] launch_pa = {1'b0, phase_acc[31 -: PHASE_W]};
    wire [ROW_W:0]   launch_ma = phase_map(launch_pa);
    wire [ROW_W:0]   launch_mb = phase_map(launch_pa + 1'b1);

    // ----------------------------------------------------------------
    // S0: launch / per-MAC context
    // ----------------------------------------------------------------
    reg               s0_active = 1'b0;
    assign mac_launch = enable && out_strobe && !s0_active && launch_ok;
    reg [COL_W-1:0]   s0_col    = {COL_W{1'b0}};
    reg [ROW_W:0]     s0_ma     = {(ROW_W+1){1'b0}};
    reg [ROW_W:0]     s0_mb     = {(ROW_W+1){1'b0}};
    reg [15:0]        s0_alpha  = 16'd0;
    reg [SAMP_W-1:0]  s0_wbase  = {SAMP_W{1'b0}};

    // ----------------------------------------------------------------
    // Pipeline qualifiers. The S1 stage (address drive) does not need a
    // separate valid bit: the launch/continuation paths set s2_v <= 1
    // directly at the same posedge they register the address. That
    // posedge is followed by the BRAM-read posedge (S2 -> S3), so by
    // the time s3_v rises the data on coeff_a_q / samp*_q matches.
    // sN_mir{a,b} carry the mirror flags so S3 can pick lane halves.
    // ----------------------------------------------------------------
    reg s2_v = 1'b0, s2_first = 1'b0, s2_last = 1'b0; reg [15:0] s2_alpha = 16'd0;
    reg s3_v = 1'b0, s3_first = 1'b0, s3_last = 1'b0; reg [15:0] s3_alpha = 16'd0;
    reg s2_mira = 1'b0, s2_mirb = 1'b0, s3_mira = 1'b0, s3_mirb = 1'b0;
    reg s4_v = 1'b0, s4_first = 1'b0, s4_last = 1'b0;
    reg s5_v = 1'b0, s5_first = 1'b0, s5_last = 1'b0;
    reg s6_v = 1'b0, s6_first = 1'b0, s6_last = 1'b0;
    reg s7_v = 1'b0, s7_first = 1'b0, s7_last = 1'b0;
    reg               s8_last  = 1'b0;

    // Lane halves of the ROM words (lane 0 = lo unless mirrored).
    wire signed [COEFF_W-1:0] a_lo = coeff_a_q[COEFF_W-1:0];
    wire signed [COEFF_W-1:0] a_hi = coeff_a_q[2*COEFF_W-1:COEFF_W];
    wire signed [COEFF_W-1:0] b_lo = coeff_b_q[COEFF_W-1:0];
    wire signed [COEFF_W-1:0] b_hi = coeff_b_q[2*COEFF_W-1:COEFF_W];
    wire signed [COEFF_W-1:0] ca0  = s3_mira ? a_hi : a_lo;
    wire signed [COEFF_W-1:0] ca1  = s3_mira ? a_lo : a_hi;
    wire signed [COEFF_W-1:0] cb0  = s3_mirb ? b_hi : b_lo;
    wire signed [COEFF_W-1:0] cb1  = s3_mirb ? b_lo : b_hi;

    (* keep = "true" *) reg signed [DATA_W-1:0]  samp0_d1 = {DATA_W{1'b0}}, samp1_d1 = {DATA_W{1'b0}};
    (* keep = "true" *) reg signed [DATA_W-1:0]  samp0_d2 = {DATA_W{1'b0}}, samp1_d2 = {DATA_W{1'b0}};
    (* keep = "true" *) reg signed [DATA_W-1:0]  samp0_d3 = {DATA_W{1'b0}}, samp1_d3 = {DATA_W{1'b0}};
    (* keep = "true" *) reg signed [COEFF_W:0]   ca0_d1 = {(COEFF_W+1){1'b0}}, ca1_d1 = {(COEFF_W+1){1'b0}};
    (* keep = "true" *) reg signed [COEFF_W:0]   ca0_d2 = {(COEFF_W+1){1'b0}}, ca1_d2 = {(COEFF_W+1){1'b0}};
    (* keep = "true" *) reg signed [COEFF_W:0]   diff0_q = {(COEFF_W+1){1'b0}}, diff1_q = {(COEFF_W+1){1'b0}};
    (* keep = "true" *) reg signed [16:0]        alpha_q = 17'd0;
    (* keep = "true" *) reg signed [COEFF_W+16:0] lerp0_q = {(COEFF_W+17){1'b0}}, lerp1_q = {(COEFF_W+17){1'b0}};
    (* keep = "true" *) reg signed [COEFF_W-1:0] blend0 = {COEFF_W{1'b0}}, blend1 = {COEFF_W{1'b0}};
    reg signed [PROD_W-1:0]  prod0       = {PROD_W{1'b0}};
    reg signed [PROD_W-1:0]  prod1       = {PROD_W{1'b0}};
    reg signed [ACC_W-1:0]   acc         = {ACC_W{1'b0}};

    // Pipelined coefficient lerp, one per lane. Alpha is unsigned Q0.16;
    // widen to 17 bits with a leading sign zero so the multiply is
    // signed-by-signed. Round-half-up on the 16-bit shift kills
    // truncation-bias harmonics.
    wire signed [COEFF_W:0] diff0 = $signed({cb0[COEFF_W-1], cb0}) - $signed({ca0[COEFF_W-1], ca0});
    wire signed [COEFF_W:0] diff1 = $signed({cb1[COEFF_W-1], cb1}) - $signed({ca1[COEFF_W-1], ca1});
    wire signed [COEFF_W + 16 : 0] lerp0_next = (diff0_q * alpha_q) + 18'sh08000;
    wire signed [COEFF_W + 16 : 0] lerp1_next = (diff1_q * alpha_q) + 18'sh08000;
    wire signed [COEFF_W : 0] blend0_next = ca0_d2 + (lerp0_q >>> 16);
    wire signed [COEFF_W : 0] blend1_next = ca1_d2 + (lerp1_q >>> 16);

    wire signed [ACC_W-1:0] prod0_ext = {{(ACC_W - PROD_W){prod0[PROD_W-1]}}, prod0};
    wire signed [ACC_W-1:0] prod1_ext = {{(ACC_W - PROD_W){prod1[PROD_W-1]}}, prod1};

    // ----------------------------------------------------------------
    // Sequencer
    // ----------------------------------------------------------------
    always @(posedge clk) begin
        if (rst) begin
            phase_acc    <= 32'd0;
            phase_carry  <= 1'b0;
            consumed_cnt <= 16'd0;
            primed       <= 1'b0;
            s0_active    <= 1'b0;
            s0_col       <= {COL_W{1'b0}};
            s0_ma        <= {(ROW_W+1){1'b0}};
            s0_mb        <= {(ROW_W+1){1'b0}};
            s0_alpha     <= 16'd0;
            s0_wbase     <= {SAMP_W{1'b0}};
            coeff_addr_a <= {COEFF_AW{1'b0}};
            coeff_addr_b <= {COEFF_AW{1'b0}};
            samp_addr0   <= {SAMP_W{1'b0}};
            samp_addr1   <= {SAMP_W{1'b0}};
            s2_v <= 1'b0; s2_first <= 1'b0; s2_last <= 1'b0; s2_alpha <= 16'd0;
            s3_v <= 1'b0; s3_first <= 1'b0; s3_last <= 1'b0; s3_alpha <= 16'd0;
            s2_mira <= 1'b0; s2_mirb <= 1'b0; s3_mira <= 1'b0; s3_mirb <= 1'b0;
            s4_v <= 1'b0; s4_first <= 1'b0; s4_last <= 1'b0;
            s5_v <= 1'b0; s5_first <= 1'b0; s5_last <= 1'b0;
            s6_v <= 1'b0; s6_first <= 1'b0; s6_last <= 1'b0;
            s7_v <= 1'b0; s7_first <= 1'b0; s7_last <= 1'b0;
            s8_last      <= 1'b0;
            samp0_d1 <= {DATA_W{1'b0}}; samp1_d1 <= {DATA_W{1'b0}};
            samp0_d2 <= {DATA_W{1'b0}}; samp1_d2 <= {DATA_W{1'b0}};
            samp0_d3 <= {DATA_W{1'b0}}; samp1_d3 <= {DATA_W{1'b0}};
            ca0_d1   <= {(COEFF_W+1){1'b0}}; ca1_d1 <= {(COEFF_W+1){1'b0}};
            ca0_d2   <= {(COEFF_W+1){1'b0}}; ca1_d2 <= {(COEFF_W+1){1'b0}};
            diff0_q  <= {(COEFF_W+1){1'b0}}; diff1_q <= {(COEFF_W+1){1'b0}};
            alpha_q  <= 17'd0;
            lerp0_q  <= {(COEFF_W+17){1'b0}}; lerp1_q <= {(COEFF_W+17){1'b0}};
            blend0   <= {COEFF_W{1'b0}}; blend1 <= {COEFF_W{1'b0}};
            prod0        <= {PROD_W{1'b0}};
            prod1        <= {PROD_W{1'b0}};
            acc          <= {ACC_W{1'b0}};
            data_out     <= {DATA_W{1'b0}};
            dvalid_out   <= 1'b0;
        end else begin
            phase_carry <= 1'b0;
            dvalid_out  <= 1'b0;

            // ---- Prime gate: wait for full buffer, then jump
            //      consumed_cnt forward so samples_avail starts at the
            //      servo setpoint (see "Startup priming" above).
            if (!primed && samples_in_cnt >= SAMP_DEPTH) begin
                primed       <= 1'b1;
                consumed_cnt <= PRIME_CONSUMED[15:0];
            end

            // ---- Rail guard: re-center (see avail_off_rail). Not on a
            //      launch cycle, which also writes consumed_cnt; a MAC
            //      in flight uses its own s0_wbase and is unaffected.
            if (avail_off_rail && !mac_launch)
                consumed_cnt <= samples_in_cnt - SAMP_SETPOINT[15:0];

            // ---- Stage propagation (default; S2 is overridden below) ----
            s3_v     <= s2_v;     s3_first <= s2_first; s3_last <= s2_last; s3_alpha <= s2_alpha;
            s3_mira  <= s2_mira;  s3_mirb  <= s2_mirb;
            s4_v     <= s3_v;     s4_first <= s3_first; s4_last <= s3_last;
            s5_v     <= s4_v;     s5_first <= s4_first; s5_last <= s4_last;
            s6_v     <= s5_v;     s6_first <= s5_first; s6_last <= s5_last;
            s7_v     <= s6_v;     s7_first <= s6_first; s7_last <= s6_last;
            s8_last  <= s7_last;

            // ---- S1: launch / address-drive ----
            if (mac_launch) begin
                // Launch new MAC: drive column-0 addresses now
                coeff_addr_a <= coeff_addr(launch_ma, {COL_W{1'b0}});
                coeff_addr_b <= coeff_addr(launch_mb, {COL_W{1'b0}});
                samp_addr0   <= consumed_cnt[SAMP_W-1:0];
                samp_addr1   <= consumed_cnt[SAMP_W-1:0] - HT[SAMP_W-1:0];
                s2_v         <= 1'b1;
                s2_first     <= 1'b1;
                s2_last      <= (HT == 1);
                s2_alpha     <= phase_acc[23 -: 16];
                s2_mira      <= launch_ma[ROW_W];
                s2_mirb      <= launch_mb[ROW_W];
                s0_ma        <= launch_ma;
                s0_mb        <= launch_mb;
                s0_alpha     <= phase_acc[23 -: 16];
                s0_wbase     <= consumed_cnt[SAMP_W-1:0];
                s0_active    <= (HT > 1);
                s0_col       <= {{(COL_W-1){1'b0}}, 1'b1};   // next cycle: drive column 1
                phase_acc    <= phase_next[31:0];
                phase_carry  <= phase_next[32];
                consumed_cnt <= consumed_cnt + {15'd0, phase_next[32]};
            end else if (s0_active) begin
                coeff_addr_a <= coeff_addr(s0_ma, s0_col);
                coeff_addr_b <= coeff_addr(s0_mb, s0_col);
                samp_addr0   <= s0_wbase - {{(SAMP_W-COL_W){1'b0}}, s0_col};
                samp_addr1   <= s0_wbase - HT[SAMP_W-1:0]
                                - {{(SAMP_W-COL_W){1'b0}}, s0_col};
                s2_v         <= 1'b1;
                s2_first     <= 1'b0;
                s2_last      <= (s0_col == HT - 1);
                s2_alpha     <= s0_alpha;
                s2_mira      <= s0_ma[ROW_W];
                s2_mirb      <= s0_mb[ROW_W];
                if (s0_col == HT - 1) begin
                    s0_active <= 1'b0;
                end else begin
                    s0_col    <= s0_col + 1'b1;
                end
            end else begin
                s2_v     <= 1'b0;
                s2_first <= 1'b0;
                s2_last  <= 1'b0;
                s2_alpha <= s0_alpha;   // hold
            end

            // ---- S3: pick lane halves, latch interpolation inputs ----
            if (s3_v) begin
                samp0_d1 <= samp0_q;
                samp1_d1 <= samp1_q;
                ca0_d1   <= $signed({ca0[COEFF_W-1], ca0});
                ca1_d1   <= $signed({ca1[COEFF_W-1], ca1});
                diff0_q  <= diff0;
                diff1_q  <= diff1;
                alpha_q  <= $signed({1'b0, s3_alpha});
            end

            // ---- S4: coefficient-lerp multiply ----
            if (s4_v) begin
                samp0_d2 <= samp0_d1;
                samp1_d2 <= samp1_d1;
                ca0_d2   <= ca0_d1;
                ca1_d2   <= ca1_d1;
                lerp0_q  <= lerp0_next;
                lerp1_q  <= lerp1_next;
            end

            // ---- S5: coefficient blend ----
            if (s5_v) begin
                samp0_d3 <= samp0_d2;
                samp1_d3 <= samp1_d2;
                blend0   <= blend0_next[COEFF_W-1:0];
                blend1   <= blend1_next[COEFF_W-1:0];
            end

            // ---- S6: sample multiply ----
            if (s6_v) begin
                prod0 <= blend0 * samp0_d3;
                prod1 <= blend1 * samp1_d3;
            end

            // ---- S7: accumulate both lanes (init on first column) ----
            if (s7_v) begin
                if (s7_first)
                    acc <= prod0_ext + prod1_ext;
                else
                    acc <= acc + prod0_ext + prod1_ext;
            end

            // ---- S8: emit output one cycle after final accumulate ----
            if (s8_last) begin
                data_out   <= sat_round(acc, OUT_SHIFT);
                dvalid_out <= 1'b1;
            end
        end
    end

    // ----------------------------------------------------------------
    // Saturating round-shift to DATA_W signed
    // ----------------------------------------------------------------
    function automatic signed [DATA_W-1:0] sat_round (
        input signed [ACC_W-1:0] value,
        input integer            shift
    );
        reg signed [ACC_W-1:0]  shifted;
        reg signed [DATA_W-1:0] max_pos;
        reg signed [DATA_W-1:0] max_neg;
        begin
            shifted = (value + (shift > 0 ? (64'sd1 <<< (shift - 1)) : 64'sd0)) >>> shift;
            max_pos = {1'b0, {(DATA_W-1){1'b1}}};
            max_neg = {1'b1, {(DATA_W-1){1'b0}}};
            if (shifted > max_pos)
                sat_round = max_pos;
            else if (shifted < max_neg)
                sat_round = max_neg;
            else
                sat_round = shifted[DATA_W-1:0];
        end
    endfunction

    // ----------------------------------------------------------------
    // Diagnostics
    // ----------------------------------------------------------------
    assign in_consumed   = phase_carry;
    assign dbg_phase_acc = phase_acc;
    assign dbg_mac_cyc   = {{($clog2(TAPS+1)-COL_W){1'b0}}, s0_col};
    assign dbg_samples_avail = samples_avail;

endmodule

`default_nettype wire
