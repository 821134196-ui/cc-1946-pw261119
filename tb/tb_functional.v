`timescale 1ns/1ps
`default_nettype none

// Functional testbench for dual_slope_adc_ctrl.
// Reports: PASS/FAIL per check, final PASS/FAIL summary.
module tb_functional;

    localparam integer NUM_PROBES  = 4;
    localparam integer PROBE_W     = 2;
    localparam integer INT_CYCLES  = 512;
    localparam integer DEINT_MAX   = 4095;
    localparam integer SYNC_STAGES = 2;
    localparam integer GAP_CYCLES  = 8;
    localparam integer FIFO_DEPTH  = 16;
    localparam integer FIFO_AW     = 4;
    localparam integer GROUP_TICKS = 2*512 + 2*4095 + 64;

    localparam [2:0] S_IDLE = 3'd0, S_ZINT = 3'd1, S_ZDE = 3'd2,
                     S_SINT = 3'd3, S_SDE = 3'd4, S_CALC = 3'd5,
                     S_GAP  = 3'd6;

    reg clk = 1'b0;
    always #10.416667 clk = ~clk;   // 48 MHz

    reg rst_n = 1'b0;
    reg enable = 1'b0;
    reg cmp_in = 1'b0;
    reg [1:0] ref_cfg_in = 2'b00;
    reg fifo_rd = 1'b0;

    wire [31:0] fifo_data;
    wire fifo_empty, fifo_full, busy, stall;
    wire [FIFO_AW:0] fifo_level;
    wire [PROBE_W-1:0] probe_ch;
    wire ref_load, ref_en, az;
    wire [1:0] ref_cfg;
    wire out_valid;
    wire [1:0]  out_probe;
    wire [11:0] out_raw;
    wire [12:0] out_code;
    wire out_over_range, out_neg_sat, out_zero_fault;

    dual_slope_adc_ctrl #(
        .NUM_PROBES(NUM_PROBES), .PROBE_W(PROBE_W),
        .INT_CYCLES(INT_CYCLES), .DEINT_MAX(DEINT_MAX),
        .SYNC_STAGES(SYNC_STAGES), .GAP_CYCLES(GAP_CYCLES),
        .FIFO_DEPTH(FIFO_DEPTH), .FIFO_AW(FIFO_AW)
    ) dut (
        .clk(clk), .rst_n(rst_n), .enable(enable), .cmp_in(cmp_in),
        .ref_cfg_in(ref_cfg_in), .fifo_rd(fifo_rd), .fifo_data(fifo_data),
        .fifo_empty(fifo_empty), .fifo_full(fifo_full), .fifo_level(fifo_level),
        .probe_ch(probe_ch), .ref_load(ref_load),
        .ref_en(ref_en), .az(az), .ref_cfg(ref_cfg), .out_valid(out_valid),
        .out_probe(out_probe), .out_raw(out_raw), .out_code(out_code),
        .out_over_range(out_over_range),
        .out_neg_sat(out_neg_sat), .out_zero_fault(out_zero_fault),
        .busy(busy), .stall(stall)
    );

    // ------------------------------------------------------------------
    // Analog model.  Level is in 1/512 of a de-integration count so all
    // arithmetic is integer and deterministic.
    //   integration  (512 ticks): +total per tick -> `total` counts
    //   de-integration          : -512 per tick   -> 1 count per tick
    // Comparator is high once the integrator is at/below zero.
    // ------------------------------------------------------------------
    integer expz [0:3];
    integer exps [0:3];
    integer lvl512 = 0;
    integer zc = 0, sc = 0;
    reg [2:0] pstate = 3'd0;

    always @(posedge clk) begin
        if (!rst_n) begin
            lvl512 = 0;
            cmp_in <= 1'b0;
            pstate <= S_IDLE;
        end else begin
            if (dut.state == S_ZINT && pstate != S_ZINT) begin
                zc     = expz[dut.probe_ch];
                sc     = exps[dut.probe_ch];
                lvl512 = 0;
            end else if (dut.state == S_SINT && pstate != S_SINT) begin
                lvl512 = 0;
            end

            case (dut.state)
                S_ZINT:          lvl512 = lvl512 + zc;
                S_SINT:          lvl512 = lvl512 + sc;
                S_ZDE, S_SDE:    if (dut.de_active) lvl512 = lvl512 - 512;
                default:         ;
            endcase

            cmp_in <= (lvl512 <= 0);
            pstate <= dut.state;
        end
    end

    // ------------------------------------------------------------------
    // Checks
    // ------------------------------------------------------------------
    integer errors = 0;
    integer checks = 0;

    task check(input cond, input [1023:0] msg);
        begin
            checks = checks + 1;
            if (!cond) begin
                $display("[%0t] FAIL: %0s", $time, msg);
                errors = errors + 1;
            end
        end
    endtask

    // Integration phases must be exactly INT_CYCLES ticks, and the
    // auto-zero and reference switches must never overlap.
    integer tint = 0;
    reg [2:0] prev_st = 3'd0;
    always @(posedge clk) if (rst_n) begin
        if (dut.az === 1'b1 && dut.ref_en === 1'b1)
            check(1'b0, "az and ref_en asserted together");
        if (dut.state == prev_st) begin
            if (dut.state == S_ZINT || dut.state == S_SINT)
                tint = tint + 1;
        end else begin
            if (prev_st == S_ZINT || prev_st == S_SINT)
                check(tint + 1 == INT_CYCLES,
                      "fixed integration phase not INT_CYCLES long");
            if (dut.state == S_ZINT || dut.state == S_SINT)
                tint = 0;
        end
        prev_st <= dut.state;
    end

    // Probe switching / reference refresh only between groups.
    reg [PROBE_W-1:0] prev_probe = {PROBE_W{1'b0}};
    reg [1:0] prev_cfg = 2'b00;
    always @(posedge clk) begin
        if (rst_n) begin
            if (ref_load && dut.state != S_GAP)
                check(1'b0, "ref_load asserted outside inter-group gap");
            if ((probe_ch !== prev_probe) && (dut.state != S_GAP))
                check(1'b0, "probe_ch changed outside inter-group gap");
            if ((ref_cfg !== prev_cfg) && (dut.state != S_GAP))
                check(1'b0, "ref_cfg changed outside inter-group gap");
            prev_probe <= probe_ch;
            prev_cfg   <= ref_cfg;
        end
    end

    // Capture results when out_valid pulses.
    reg [11:0] cap_raw;
    reg [12:0] cap_code;
    reg [1:0]  cap_probe;
    reg        cap_over = 1'b0, cap_neg = 1'b0;
    integer    cap_count = 0;

    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            cap_raw   <= out_raw;
            cap_code  <= out_code;
            cap_over  <= out_over_range;
            cap_neg   <= out_neg_sat;
            cap_probe <= out_probe;
            cap_count <= cap_count + 1;
        end
    end

    // Wait for the next out_valid, return captured fields.  out_valid is
    // a registered pulse, so after the edge that sets it the payload and
    // capture registers hold the finished record.
    task next_result(output [1:0] p, output [11:0] raw,
                     output [12:0] code, output over);
        integer guard;
        begin
            guard = 0;
            @(posedge clk);
            while (out_valid !== 1'b1 && guard < 400000) begin
                @(posedge clk);
                guard = guard + 1;
            end
            check(out_valid === 1'b1, "timed out waiting for out_valid");
            @(negedge clk);   // capture registers settled
            p    = cap_probe;
            raw  = cap_raw;
            code = cap_code;
            over = cap_over;
        end
    endtask

    // Wait until the FIFO is full or `limit` clock edges have elapsed.
    task wait_full(input integer limit);
        integer n;
        begin
            n = 0;
            while (!fifo_full && n < limit) begin
                @(posedge clk);
                n = n + 1;
            end
        end
    endtask

    integer pops_total = 0;
    task fifo_pop(output [31:0] d);
        begin
            @(negedge clk);
            check(!fifo_empty, "FIFO underflow on pop");
            d = fifo_data;
            fifo_rd = 1'b1;
            @(negedge clk);
            fifo_rd = 1'b0;
            pops_total = pops_total + 1;
        end
    endtask

    integer Li;
    reg [1:0]  rp;
    reg [11:0] rraw;
    reg [12:0] rcode;
    reg        rover;
    reg [31:0] fword;
    integer    diff;
    integer    err_before;
    integer    grp_done;
    reg        over_seen = 1'b0;
    integer    cap_count_snapshot;

    // ------------------------------------------------------------------
    // Main sequence
    // ------------------------------------------------------------------
    initial begin
        $dumpfile("sim/functional.vcd");
        $dumpvars(0, tb_functional);

        fifo_rd = 1'b0;
        // Per-probe de-integration counts (baseline, baseline+charge).
        expz[0] = 300; exps[0] = 800;
        expz[1] = 1200; exps[1] = 400;    // zero larger than input code
        expz[2] = 100; exps[2] = 100;     // zero == input -> code 0
        expz[3] = 50;  exps[3] = 3150;

        repeat (4) @(posedge clk);
        rst_n <= 1'b1;
        repeat (4) @(posedge clk);

        // =============================================================
        $display("TEST1: normal round-robin conversions");
        enable <= 1'b1;
        ref_cfg_in <= 2'b01;

        for (Li = 0; Li < 8; Li = Li + 1) begin
            next_result(rp, rraw, rcode, rover);
            $display("  grp %0d: probe %0d raw %0d (exp %0d) code %0d (exp %0d) over %b",
                     Li, rp, rraw, exps[rp], $signed(rcode),
                     exps[rp] - expz[rp], rover);
            check(rp == (Li % 4), "probe did not round-robin");
            diff = rraw - exps[rp];
            check(diff >= -5 && diff <= 5, "raw count far from input");
            check($signed(rcode) === $signed(exps[rp] - expz[rp]),
                  "signed code != raw - zero");
            check(rover == 1'b0, "unexpected over-range");
            check(cap_neg === 1'b0, "unexpected negative saturation");
            check(fifo_level == 8'd1, "FIFO level not 1 before pop");
            fifo_pop(fword);
            check(fword[11:0]  == rraw,  "FIFO raw != captured raw");
            check(fword[26:14] == rcode, "FIFO code != captured code");
            check(fword[13:12] == rp,    "FIFO probe != captured probe");
            check(fword[27] == 1'b0 && fword[28] == 1'b0, "FIFO flags set");
        end
        check(out_zero_fault === 1'b0, "unexpected zero fault");
        check(ref_cfg == 2'b01, "reference config not latched");

        // Draining must have returned the same eight records.
        check(fifo_empty === 1'b1, "FIFO not empty after TEST1 drain");

        // =============================================================
        $display("TEST2: over-range signal (input beyond 4095 counts)");
        exps[2] = 5000;                  // probe 2 cannot finish de-integration
        over_seen = 1'b0;
        for (Li = 0; Li < 4; Li = Li + 1) begin
            next_result(rp, rraw, rcode, rover);
            $display("  ovf grp: probe %0d raw %0d code %0d over %b",
                     rp, rraw, $signed(rcode), rover);
            check(rp == Li, "over-range sequence probe");
            check(fifo_level == 8'd1, "FIFO level before pop");
            fifo_pop(fword);
            if (rp == 2'd2) begin
                check(fword[11:0] == 12'd4095, "over-range raw not saturated");
                check(rover === 1'b1 && fword[27] === 1'b1,
                      "over-range flag missing");
                diff = $signed(fword[26:14]) - (4095 - expz[2]);
                check(diff >= -5 && diff <= 5, "over-range code wrong");
                over_seen = 1'b1;
            end else begin
                check(rover === 1'b0 && fword[27] === 1'b0,
                      "spurious over-range on good group");
            end
        end
        check(over_seen === 1'b1, "over-range group not on probe 2");
        exps[2] = 100;

        // =============================================================
        $display("TEST3: zero phase cannot balance (comparator stuck)");
        // Probe 3's zero phase times out: no record for that group, the
        // group still ends on time, and probe 3 re-measures its own zero
        // on its next turn (never reusing the timed-out value).
        expz[3] = 5000;
        for (Li = 0; Li < 3; Li = Li + 1) begin
            next_result(rp, rraw, rcode, rover);
            fifo_pop(fword);
            check(rp == Li, "sequence before zero-fault group");
            check(fword[13:12] == Li, "FIFO probe before zero-fault group");
        end
        check(out_zero_fault === 1'b0, "zero fault set too early");
        // The faulty probe-3 group emits nothing; the next record is
        // probe 0's and the fault flag must be up by then.
        next_result(rp, rraw, rcode, rover);
        fifo_pop(fword);
        check(rp == 2'd0, "zero-fault group emitted a record");
        $display("  zero fault flagged after %0d probe-3 attempts",
                 (cap_count - 8));
        check(out_zero_fault === 1'b1, "zero fault not reported");
        // Probe 3 comes around again with a good baseline; its zero must
        // be freshly measured (50), not the timed-out value.
        expz[3] = 50;
        for (Li = 0; Li < 3; Li = Li + 1) begin
            next_result(rp, rraw, rcode, rover);
            fifo_pop(fword);
            check(rp == Li + 1, "recovery sequence probe");
            check(fword[13:12] == Li + 1, "recovery FIFO probe");
        end
        diff = $signed(fword[26:14]) - (exps[3] - 50);
        check(diff >= -4 && diff <= 4, "stale zero reused after fault");
        check(fword[11:0] >= exps[3] - 5 && fword[11:0] <= exps[3] + 5,
              "recovered raw bad");

        // =============================================================
        $display("TEST4: FIFO backlog and backpressure");
        // Drain whatever is pending.
        while (!fifo_empty) fifo_pop(fword);
        pops_total = 0;

        // Let the controller run with no reads until the FIFO fills.
        wait_full(400000);
        check(fifo_full === 1'b1, "FIFO did not fill");
        check(fifo_level == FIFO_DEPTH, "FIFO level not at depth");
        check(stall === 1'b1, "stall not asserted with full FIFO");
        check(dut.state == S_GAP, "controller did not hold in gap when full");
        // Nothing was dropped on the way in.
        check(pops_total + fifo_level == FIFO_DEPTH,
              "records lost instead of backpressure");
        // With no room the controller must not start another group.
        // Let the out_valid capture pipeline settle first.
        repeat (4) @(posedge clk);
        cap_count_snapshot = cap_count;
        repeat (2 * GROUP_TICKS) @(posedge clk);
        check(fifo_full === 1'b1, "FIFO drained without a read");
        check(cap_count_snapshot == cap_count,
              "controller converted a group with a full FIFO");

        // Drain: every buffered record must be well formed.
        for (Li = 0; Li < FIFO_DEPTH; Li = Li + 1) begin
            fifo_pop(fword);
            check(fword[27] == 1'b0, "backlog record over-range");
            check(fword[28] == 1'b0, "backlog record neg-sat");
            check(fword[13:12] <= 2'd3, "backlog probe field corrupt");
            diff = fword[11:0] - exps[fword[13:12]];
            check(diff >= -5 && diff <= 5, "backlog raw count corrupt");
            diff = $signed(fword[26:14]) -
                   (exps[fword[13:12]] - expz[fword[13:12]]);
            check(diff >= -4 && diff <= 4, "backlog code corrupt");
        end
        check(fifo_empty === 1'b1, "FIFO not empty after drain");
        check(stall === 1'b0, "stall stuck after drain");
        // Room again -> the controller must refill on its own.
        wait_full(400000);
        check(fifo_full === 1'b1, "controller did not resume after drain");
        check(fifo_level == FIFO_DEPTH, "resumed FIFO level not at depth");
        while (!fifo_empty) fifo_pop(fword);

        repeat (10) @(posedge clk);
        if (errors == 0)
            $display("RESULT: PASS (%0d checks)", checks);
        else
            $display("RESULT: FAIL (%0d errors / %0d checks)", errors, checks);
        $finish;
    end

    // Global watchdog
    initial begin
        #20_000_000;
        $display("RESULT: FAIL (watchdog)");
        $finish;
    end

endmodule
`default_nettype wire
