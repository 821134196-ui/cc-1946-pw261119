//======================================================================
// dual_slope_adc_ctrl.v
//
// Dual-slope charge-readout sequencer for a microfluidic probe front end.
//
// One conversion group (one probe channel) is:
//
//   ZINT  : auto-zero phase, integrator input forced to the front-end
//           zero / baseline, fixed INT_CYCLES (512) ticks, AZ asserted.
//   ZDE   : reference de-integration of the zero baseline until the
//           comparator flips, or until DEINT_MAX (4095) ticks ->
//           zero measurement failed.
//   SINT  : fixed INT_CYCLES (512) tick integration of the probe signal.
//   SDE   : reference de-integration of the signal until the comparator
//           flips, or deadline at DEINT_MAX (4095) -> over-range.
//   CALC  : signed code = signal_raw - zero_raw (same group), clamp and
//           flag, push one record into the readout FIFO.
//   GAP   : between groups.  Probe channel mux and reference DAC config
//           are changed ONLY here; REF_LOAD is pulsed here.
//
// Comparator is asynchronous: it is re-synchronised with SYNC_STAGES
// flops.  The de-integration counter counts synchronised reference ticks,
// so a comparator edge that is visible on the last allowed tick
// (dcnt == DEINT_MAX) is accepted as an in-range conversion; a level that
// is still unchanged on that tick ends the group with over_range=1.
//
// All counters are bounded, so a stuck comparator can never hang a group:
// the zero phase gives up at DEINT_MAX and reports a zero fault (no record
// is emitted and the next group always re-measures its own zero), the
// signal phase gives up at DEINT_MAX and emits a saturated raw count with
// over_range set.
//
// Readout buffering: FIFO_DEPTH * 32 bit = 64 bytes with the defaults,
// plus the small control counters.  Total storage is far below 3 KiB.
//======================================================================
`timescale 1ns/1ps
`default_nettype none

module dual_slope_adc_ctrl #(
    parameter integer NUM_PROBES  = 4,     // round-robin probe channels
    parameter integer PROBE_W     = 2,     // clog2(NUM_PROBES)
    parameter integer INT_CYCLES  = 512,   // fixed integration ticks
    parameter integer DEINT_MAX   = 4095,  // max de-integration counts
    parameter integer SYNC_STAGES = 2,     // comparator synchroniser depth
    parameter integer GAP_CYCLES  = 8,     // inter-group setup ticks
    parameter integer FIFO_DEPTH  = 16,    // readout records
    parameter integer FIFO_AW     = 4     // clog2(FIFO_DEPTH)
) (
    input  wire                 clk,
    input  wire                 rst_n,
    input  wire                 enable,       // run continuously while high
    input  wire                 cmp_in,       // asynchronous comparator
    input  wire [1:0]           ref_cfg_in,   // reference DAC config
    input  wire                 fifo_rd,      // host readout pop
    output wire [31:0]          fifo_data,
    output wire                 fifo_empty,
    output wire                 fifo_full,
    output wire [FIFO_AW:0]     fifo_level,

    output reg  [PROBE_W-1:0]   probe_ch,      // probe mux select
    output reg                  ref_load,      // one-cycle ref refresh
    output reg                  ref_en,        // reference to integrator
    output reg                  az,            // auto-zero switch
    output reg  [1:0]           ref_cfg,       // latched reference config

    output reg                  out_valid,     // one-cycle sample strobe
    output reg  [PROBE_W-1:0]   out_probe,     // probe owning this record
    output reg  [11:0]          out_raw,       // raw de-integration count
    output reg  [12:0]          out_code,      // raw - zero, signed
    output reg                  out_over_range,// signal de-integration timeout
    output reg                  out_neg_sat,   // code at -4095 (neg full scale)
    output reg                  out_zero_fault,// sticky: zero phase timeout

    output wire                 busy,          // conversion in progress
    output wire                 stall          // gap held by FIFO backpressure
);

    // ---------------------------------------------------------------
    // State encoding and storage
    // ---------------------------------------------------------------
    localparam [2:0] S_IDLE  = 3'd0,
                     S_ZINT  = 3'd1,
                     S_ZDE   = 3'd2,
                     S_SINT  = 3'd3,
                     S_SDE   = 3'd4,
                     S_CALC  = 3'd5,
                     S_GAP   = 3'd6;

    // 13-bit signed full scale for the offset-corrected code.  The most
    // negative code the loop can actually produce is bounded by the
    // comparator synchroniser latency: with zero at DEINT_MAX the
    // earliest observable transition gives raw SYNC_STAGES+1, so the
    // negative full-scale point is -(DEINT_MAX-(SYNC_STAGES+1)).
    localparam signed [12:0] CODE_MAX = 13'sd4095;
    localparam signed [12:0] CODE_MIN = -13'sd4095;
    localparam integer       NEG_FS_MAG = DEINT_MAX - SYNC_STAGES - 1;
    localparam signed [12:0] NEG_FS     = -NEG_FS_MAG;

    reg [2:0]   state;
    reg [15:0]  int_cnt;
    reg [11:0]  dcnt;
    reg [7:0]   gap_cnt;
    reg         de_active;
    reg         cmp_ref;       // comparator level when de-integration starts

    reg [11:0]  zero_cnt;      // zero measurement of THIS group only
    reg [11:0]  sig_raw;
    reg [PROBE_W-1:0] sig_probe;
    reg         sig_over;

    reg [SYNC_STAGES-1:0] cmp_chain;

    reg [FIFO_AW-1:0] wr_ptr, rd_ptr;
    reg [FIFO_AW:0]   fifo_cnt;
    reg [31:0]        fifo_mem [0:FIFO_DEPTH-1];

    // ---------------------------------------------------------------
    // Comparator synchroniser (works for any SYNC_STAGES >= 1)
    // ---------------------------------------------------------------
    wire cmp_sync = cmp_chain[SYNC_STAGES-1];

    genvar gi;
    generate
        for (gi = 0; gi < SYNC_STAGES; gi = gi + 1) begin : g_cmp_sync
            always @(posedge clk or negedge rst_n) begin
                if (!rst_n)
                    cmp_chain[gi] <= 1'b0;
                else if (gi == 0)
                    cmp_chain[gi] <= cmp_in;
                else
                    cmp_chain[gi] <= cmp_chain[gi-1];
            end
        end
    endgenerate

    // ---------------------------------------------------------------
    // FIFO
    // ---------------------------------------------------------------
    wire fifo_empty_w = (fifo_cnt == {FIFO_AW+1{1'b0}});
    wire fifo_full_w  = (fifo_cnt == FIFO_DEPTH[FIFO_AW:0]);
    wire push         = (state == S_CALC);   // never full here: groups are
                                             // only started with a free slot
    wire pop          = fifo_rd && !fifo_empty_w;

    assign fifo_data     = fifo_mem[rd_ptr];
    assign fifo_empty    = fifo_empty_w;
    assign fifo_full     = fifo_full_w;
    assign fifo_level    = fifo_cnt;

    // ---------------------------------------------------------------
    // Offset-corrected result (combinational, captured in S_CALC)
    // ---------------------------------------------------------------
    wire signed [12:0] diff_s =
        $signed({1'b0, sig_raw}) - $signed({1'b0, zero_cnt});

    wire [12:0] calc_code = (diff_s > CODE_MAX) ? CODE_MAX :
                            (diff_s < CODE_MIN) ? CODE_MIN : diff_s;
    wire        calc_over = sig_over;
    wire        calc_neg  = (diff_s <= NEG_FS);

    // {spare[3], neg_sat, over_range, code[12:0], probe[1:0], raw[11:0]}
    wire [31:0] fifo_pack = {3'b000, calc_neg, calc_over, calc_code,
                             sig_probe, sig_raw};

    assign busy  = (state != S_IDLE);
    assign stall = enable && fifo_full_w &&
                   ((state == S_IDLE) || (state == S_GAP));

    // ---------------------------------------------------------------
    // Group sequencing
    // ---------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            state          <= S_IDLE;
            int_cnt        <= 16'd0;
            dcnt           <= 12'd0;
            gap_cnt        <= 8'd0;
            de_active      <= 1'b0;
            cmp_ref        <= 1'b0;
            zero_cnt       <= 12'd0;
            sig_raw        <= 12'd0;
            sig_probe      <= {PROBE_W{1'b0}};
            sig_over       <= 1'b0;
            probe_ch       <= {PROBE_W{1'b0}};
            ref_load       <= 1'b0;
            ref_en         <= 1'b0;
            az             <= 1'b0;
            ref_cfg        <= 2'b00;
            out_valid      <= 1'b0;
            out_raw        <= 12'd0;
            out_probe      <= {PROBE_W{1'b0}};
            out_code       <= 13'sd0;
            out_over_range <= 1'b0;
            out_neg_sat    <= 1'b0;
            out_zero_fault <= 1'b0;
        end else begin
            out_valid <= 1'b0;
            ref_load  <= 1'b0;

            case (state)
            // ---------------------------------------------------
            S_IDLE: begin
                if (enable && !fifo_full_w) begin
                    state      <= S_ZINT;
                    int_cnt    <= 16'd0;
                    az         <= 1'b1;
                    ref_en     <= 1'b0;
                    de_active  <= 1'b0;
                    zero_cnt   <= 12'd0;
                    sig_raw    <= 12'd0;
                    sig_probe  <= probe_ch;
                    sig_over   <= 1'b0;
                end
            end

            // ---------------------------------------------------
            // Zero (baseline) integration, fixed length.
            S_ZINT: begin
                az <= 1'b1;
                if (int_cnt == INT_CYCLES-1) begin
                    int_cnt   <= 16'd0;
                    az        <= 1'b0;
                    ref_en    <= 1'b1;
                    de_active <= 1'b0;
                    state     <= S_ZDE;
                end else begin
                    int_cnt <= int_cnt + 16'd1;
                end
            end

            // ---------------------------------------------------
            // Zero de-integration.  Ends on comparator transition or
            // at the DEINT_MAX deadline (zero fault).
            S_ZDE: begin
                ref_en <= 1'b1;
                if (!de_active) begin
                    de_active <= 1'b1;
                    dcnt      <= 12'd0;
                    cmp_ref   <= cmp_sync;
                end else if (cmp_sync != cmp_ref) begin
                    zero_cnt   <= dcnt;
                    de_active  <= 1'b0;
                    ref_en     <= 1'b0;
                    int_cnt    <= 16'd0;
                    state      <= S_SINT;
                end else if (dcnt == DEINT_MAX[11:0]) begin
                    out_zero_fault <= 1'b1;
                    // Group ends at the deadline; advance to next probe.
                    state      <= S_GAP;
                    gap_cnt    <= 8'd0;
                    az         <= 1'b0;
                    ref_en     <= 1'b0;
                    de_active  <= 1'b0;
                    // Never carry a zero measurement across a group boundary.
                    zero_cnt   <= 12'd0;
                    // Probe switch and reference refresh are legal only here.
                    probe_ch   <= (probe_ch == NUM_PROBES-1) ? {PROBE_W{1'b0}}
                                                              : probe_ch + 1'b1;
                    ref_cfg    <= ref_cfg_in;
                    ref_load   <= 1'b1;
                end else begin
                    dcnt <= dcnt + 12'd1;
                end
            end

            // ---------------------------------------------------
            // Signal integration, fixed length.
            S_SINT: begin
                az <= 1'b0;
                if (int_cnt == INT_CYCLES-1) begin
                    int_cnt   <= 16'd0;
                    ref_en    <= 1'b1;
                    de_active <= 1'b0;
                    state     <= S_SDE;
                end else begin
                    int_cnt <= int_cnt + 16'd1;
                end
            end

            // ---------------------------------------------------
            // Signal de-integration.  Comparator transition on the last
            // allowed tick is in range; no transition by then is
            // over-range and the raw count saturates at DEINT_MAX.
            S_SDE: begin
                ref_en <= 1'b1;
                if (!de_active) begin
                    de_active <= 1'b1;
                    dcnt      <= 12'd0;
                    cmp_ref   <= cmp_sync;
                    sig_over  <= 1'b0;
                end else if (cmp_sync != cmp_ref) begin
                    sig_raw   <= dcnt;
                    sig_over  <= 1'b0;
                    de_active <= 1'b0;
                    ref_en    <= 1'b0;
                    state     <= S_CALC;
                end else if (dcnt == DEINT_MAX[11:0]) begin
                    sig_raw   <= DEINT_MAX[11:0];
                    sig_over  <= 1'b1;
                    de_active <= 1'b0;
                    ref_en    <= 1'b0;
                    state     <= S_CALC;
                end else begin
                    dcnt <= dcnt + 12'd1;
                end
            end

            // ---------------------------------------------------
            // Publish the result, one record, then inter-group gap.
            S_CALC: begin
                out_raw        <= sig_raw;
                out_probe      <= sig_probe;
                out_code       <= calc_code;
                out_over_range <= calc_over;
                out_neg_sat    <= calc_neg;
                out_valid        <= 1'b1;
                fifo_mem[wr_ptr] <= fifo_pack;
                state      <= S_GAP;
                gap_cnt    <= 8'd0;
                az         <= 1'b0;
                ref_en     <= 1'b0;
                de_active  <= 1'b0;
                zero_cnt   <= 12'd0;
                probe_ch   <= (probe_ch == NUM_PROBES-1) ? {PROBE_W{1'b0}}
                                                          : probe_ch + 1'b1;
                ref_cfg    <= ref_cfg_in;
                ref_load   <= 1'b1;
            end

            // ---------------------------------------------------
            // Between groups: probes/reference already switched on entry.
            // Hold here while the host has not drained the FIFO.
            S_GAP: begin
                if (gap_cnt == GAP_CYCLES-1) begin
                    if (!enable) begin
                        state <= S_IDLE;
                    end else if (!fifo_full_w) begin
                        state      <= S_ZINT;
                        int_cnt    <= 16'd0;
                        az         <= 1'b1;
                        ref_en     <= 1'b0;
                        de_active  <= 1'b0;
                        zero_cnt   <= 12'd0;   // fresh zero every group
                        sig_raw    <= 12'd0;
                        sig_probe  <= probe_ch;
                        sig_over   <= 1'b0;
                    end
                    // else: stay in S_GAP, stall asserted
                end else begin
                    gap_cnt <= gap_cnt + 8'd1;
                end
            end

            default: state <= S_IDLE;
            endcase
        end
    end

    // ---------------------------------------------------------------
    // FIFO pointers / level (handles simultaneous push and pop)
    // ---------------------------------------------------------------
    always @(posedge clk or negedge rst_n) begin
        if (!rst_n) begin
            wr_ptr   <= {FIFO_AW{1'b0}};
            rd_ptr   <= {FIFO_AW{1'b0}};
            fifo_cnt <= {(FIFO_AW+1){1'b0}};
        end else begin
            if (push)
                wr_ptr <= wr_ptr + 1'b1;
            if (pop)
                rd_ptr <= rd_ptr + 1'b1;

            case ({push, pop})
                2'b10:   fifo_cnt <= fifo_cnt + 1'b1;
                2'b01:   fifo_cnt <= fifo_cnt - 1'b1;
                default: fifo_cnt <= fifo_cnt;
            endcase
        end
    end

endmodule

`default_nettype wire
