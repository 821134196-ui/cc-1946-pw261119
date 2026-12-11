`timescale 1ns/1ps
`default_nettype none

// Directed edge-case testbench.  The comparator is driven open-loop so
// that its transition lands on chosen de-integration ticks, including
// the very last allowed tick.
module tb_edge;

    localparam integer NUM_PROBES  = 4;
    localparam integer PROBE_W     = 2;
    localparam integer INT_CYCLES  = 512;
    localparam integer DEINT_MAX   = 4095;
    localparam integer FIFO_DEPTH  = 16;
    localparam integer FIFO_AW     = 4;
    localparam [2:0] S_ZINT = 3'd1, S_ZDE = 3'd2, S_SINT = 3'd3,
                     S_SDE = 3'd4, S_CALC = 3'd5, S_GAP = 3'd6;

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
    wire [PROBE_W-1:0] out_probe;
    wire [11:0] out_raw;
    wire [12:0] out_code;
    wire out_over_range, out_neg_sat, out_zero_fault;

    dual_slope_adc_ctrl #(
        .NUM_PROBES(NUM_PROBES), .PROBE_W(PROBE_W),
        .INT_CYCLES(INT_CYCLES), .DEINT_MAX(DEINT_MAX),
        .SYNC_STAGES(SYNC_STAGES), .GAP_CYCLES(8),
        .FIFO_DEPTH(FIFO_DEPTH), .FIFO_AW(FIFO_AW)
    ) dut (
        .clk(clk), .rst_n(rst_n), .enable(enable), .cmp_in(cmp_in),
        .ref_cfg_in(ref_cfg_in), .fifo_rd(fifo_rd), .fifo_data(fifo_data),
        .fifo_empty(fifo_empty), .fifo_full(fifo_full), .fifo_level(fifo_level),
        .probe_ch(probe_ch), .ref_load(ref_load),
        .ref_en(ref_en), .az(az), .ref_cfg(ref_cfg), .out_valid(out_valid),
        .out_probe(out_probe), .out_raw(out_raw), .out_code(out_code),
        .out_over_range(out_over_range), .out_neg_sat(out_neg_sat),
        .out_zero_fault(out_zero_fault), .busy(busy), .stall(stall)
    );

    // ------------------------------------------------------------------
    // Open-loop comparator: cmp_in rises so that the synchronised level
    // changes on the de-integration tick equal to ztick (zero phase) or
    // stick (signal phase).  A value above DEINT_MAX means "never".
    // With SYNC_STAGES=2 the RTL compares pre-edge, so asserting at
    // dcnt == tick-3 makes the transition visible on tick `tick`.
    // ------------------------------------------------------------------
    localparam integer SYNC_STAGES = 2;
    localparam integer LEAD = 3;      // = SYNC_STAGES + 1 for SYNC_STAGES=2
    integer ztick = 4096;
    integer stick = 4096;

    always @(posedge clk) begin
        if (!rst_n) begin
            cmp_in <= 1'b0;
        end else if (dut.state == S_ZDE && dut.de_active &&
                     (dut.dcnt + LEAD >= ztick)) begin
            cmp_in <= 1'b1;
        end else if (dut.state == S_SDE && dut.de_active &&
                     (dut.dcnt + LEAD >= stick)) begin
            cmp_in <= 1'b1;
        end else begin
            cmp_in <= 1'b0;
        end
    end

    // ------------------------------------------------------------------
    integer errors = 0, checks = 0;
    task check(input cond, input [1023:0] msg);
        begin
            checks = checks + 1;
            if (!cond) begin
                $display("[%0t] FAIL: %0s", $time, msg);
                errors = errors + 1;
            end
        end
    endtask

    reg [11:0] cap_raw;
    reg [12:0] cap_code;
    reg [1:0]  cap_probe;
    reg        cap_over, cap_neg;
    integer    cap_count = 0;

    always @(posedge clk) begin
        if (rst_n && out_valid) begin
            cap_count <= cap_count + 1;
            cap_raw <= out_raw; cap_code <= out_code;
            cap_over <= out_over_range; cap_neg <= out_neg_sat;
            cap_probe <= out_probe;
        end
    end

    task next_result(output [1:0] p, output [11:0] raw,
                     output [12:0] code, output over, output neg);
        integer guard;
        begin
            guard = 0;
            @(posedge clk);
            while (out_valid !== 1'b1 && guard < 100000) begin
                @(posedge clk); guard = guard + 1;
            end
            check(out_valid === 1'b1, "timeout waiting for out_valid");
            @(negedge clk);
            p = cap_probe; raw = cap_raw; code = cap_code;
            over = cap_over; neg = cap_neg;
        end
    endtask

    task pop(output [31:0] d);
        begin
            @(negedge clk);
            check(!fifo_empty, "FIFO underflow");
            d = fifo_data; fifo_rd = 1'b1;
            @(negedge clk); fifo_rd = 1'b0;
        end
    endtask

    // Probe switch and reference refresh must be confined to the gap.
    reg [1:0] pp = 0;
    always @(posedge clk) if (rst_n) begin
        if (ref_load && dut.state != S_GAP)
            check(1'b0, "ref_load outside gap");
        if ((probe_ch !== pp) && (dut.state != S_GAP))
            check(1'b0, "probe_ch changed outside gap");
        pp <= probe_ch;
    end

    integer Li;
    integer cc0;
    reg [1:0] p;
    reg [11:0] raw;
    reg [12:0] code;
    reg over, neg;
    reg [31:0] fw;

    initial begin
        $dumpfile("sim/edge.vcd");
        $dumpvars(0, tb_edge);
        repeat (4) @(posedge clk);
        rst_n <= 1'b1;
        repeat (4) @(posedge clk);
        enable <= 1'b1;
        ref_cfg_in <= 2'b10;

        // -------------------------------------------------------------
        $display("EDGE1: comparator flips exactly on the deadline tick");
        // Zero phase flips early, signal phase flips on dcnt == 4095.
        ztick = 400; stick = 4095;
        next_result(p, raw, code, over, neg);
        $display("  probe %0d raw %0d code %0d over %b neg %b",
                 p, raw, $signed(code), over, neg);
        check(raw == 12'd4095, "deadline-tick flip not counted");
        check(over === 1'b0, "deadline-tick flip wrongly over-range");
        check($signed(code) == $signed(4095 - 400), "deadline code wrong");
        pop(fw);
        check(fw == {3'b000, 1'b0, 1'b0, 13'sd3695, 2'd0, 12'd4095},
              "deadline FIFO record wrong");

        // -------------------------------------------------------------
        $display("EDGE2: comparator one tick later -> over-range");
        // Probe 1: zero flips at 400, signal needs 4096 ticks.
        ztick = 400; stick = 4096;
        next_result(p, raw, code, over, neg);
        $display("  probe %0d raw %0d code %0d over %b neg %b",
                 p, raw, $signed(code), over, neg);
        check(raw == 12'd4095, "over-range raw not at max");
        check(over === 1'b1, "over-range not flagged");
        check($signed(code) == $signed(4095 - 400), "over-range code wrong");
        pop(fw);
        check(fw[27] === 1'b1, "over-range bit missing in FIFO");

        // -------------------------------------------------------------
        $display("EDGE3: negative full scale (zero >> signal)");
        // Probe 2: zero flips at 4095, signal already balanced at 0.
        ztick = 4095; stick = 0;
        next_result(p, raw, code, over, neg);
        $display("  probe %0d raw %0d code %0d over %b neg %b",
                 p, raw, $signed(code), over, neg);
        // Earliest observable transition is raw == SYNC_STAGES+1.
        check(raw == SYNC_STAGES + 1,
              "zero-signal raw should be at the latency floor");
        check(over === 1'b0, "negative case flagged over-range");
        check(neg === 1'b1, "negative saturation not flagged");
        check($signed(code) == -13'sd4095 + (SYNC_STAGES + 1),
              "negative code wrong");
        pop(fw);
        check(fw[28] === 1'b1, "neg-sat bit missing in FIFO");
        check($signed(fw[26:14]) == -13'sd4095 + (SYNC_STAGES + 1),
              "FIFO negative code wrong");

        // -------------------------------------------------------------
        $display("EDGE4: zero phase stuck -> fault, no record, fresh zero");
        // Probe 3's zero can never balance (ztick beyond the deadline).
        // The group ends at the deadline, emits no record, and probe 3
        // re-measures its zero on its next turn.
        ztick = 5000; stick = 100;
        wait (dut.state == S_ZINT && dut.probe_ch == 2'd3);
        cc0 = cap_count;
        wait (dut.state == S_GAP && dut.probe_ch == 2'd0);
        @(posedge clk);
        check(out_zero_fault === 1'b1, "zero fault not flagged");
        check(cap_count == cc0, "zero-fault group emitted a record");
        // Later groups all use a good zero (4000) and signal 100; probe
        // 3 must recover on its next turn rather than reuse the fault.
        ztick = 4000; stick = 100;
        for (Li = 0; Li < 3; Li = Li + 1) begin          // probes 0,1,2
            next_result(p, raw, code, over, neg); pop(fw);
            check(p == Li, "post-fault probe sequence");
            check($signed(code) == -13'sd3900, "post-fault code wrong");
        end
        next_result(p, raw, code, over, neg); pop(fw);
        check(p == 2'd3, "recovery group not probe 3");
        $display("  recovers: probe %0d raw %0d code %0d (expected 100-4000)",
                 p, raw, $signed(code));
        check($signed(code) == -13'sd3900, "stale/lost zero after fault");
        // -3900 is inside the reachable negative range, so no saturation.
        check(neg === 1'b0, "spurious negative saturation");

        // -------------------------------------------------------------
        $display("EDGE5: disabled controller sits idle, then restarts");
        enable <= 1'b0;
        // Wait for the current group to finish, then check idle.
        repeat (4 * (2*INT_CYCLES + 3*DEINT_MAX + 64)) @(posedge clk);
        check(busy === 1'b0, "controller not idle after enable low");
        check(dut.state == 3'd0, "state not IDLE");
        enable <= 1'b1;
        ztick = 200; stick = 300;
        next_result(p, raw, code, over, neg); pop(fw);
        check($signed(code) == 13'sd100, "restart conversion wrong");

        repeat (10) @(posedge clk);
        if (errors == 0) $display("RESULT: PASS (%0d checks)", checks);
        else $display("RESULT: FAIL (%0d errors / %0d checks)", errors, checks);
        $finish;
    end

    initial begin
        #5_000_000;
        $display("RESULT: FAIL (watchdog)");
        $finish;
    end

endmodule
`default_nettype wire
