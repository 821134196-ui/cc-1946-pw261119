# Dual-slope ADC sequencer — microfluidic probe charge readout

Verilog-2001/2012 RTL for a dual-slope integrating ADC front end with
per-group zero (offset) cancellation.

## Purpose

Each probe of a microfluidic chip has a charge-sensitive front end with a
significant zero offset.  A measurement of the raw charge therefore has to
be referenced to that channel's own zero point, measured in the same
group.  This controller sequences:

1. **Zero integration** — input forced to the front-end baseline
   (`az=1`), fixed 512 ticks.
2. **Zero de-integration** (`ref_en=1`) until the comparator flips, max
   4095 ticks.  The result is the zero count `N0` for this group.
3. **Signal integration** — probe input selected (`az=0`), fixed 512 ticks.
4. **Signal de-integration** until the comparator flips, max 4095 ticks.
   The result is the raw count `Ns`; hitting the deadline means
   over-range.
5. **Calc** — signed code `Ns - N0`, clamped to `[-4095, +4095]`, written
   as one 32-bit record into the readout FIFO.
6. **Gap** — probe mux and reference config switch here only.

## Timing

* Clock `clk` = **48 MHz** (20.833 ns period).
* Fixed integration: **512 ticks** (`INT_CYCLES`) = 10.67 µs per phase.
* De-integration: up to **4095 counts** (`DEINT_MAX`) = 85.3 µs.
* No-read groups: at most `2*512 + 2*4095 + gap` ≈ 178 µs per probe.

The integration phase length is a parameter and the testbench checks it
tick-exactly.

## Comparator handling

The comparator is asynchronous and passes through `SYNC_STAGES` (default
2) flops before the counter sees it.  Consequence and choice:

* A transition that becomes visible on the **last allowed tick**
  (`dcnt == DEINT_MAX`) is accepted as in-range.  Only a comparator that
  is still at its starting level on that tick sets `over_range`.
* Because the earliest observable transition is at `dcnt ==
  SYNC_STAGES+1`, the most negative code the loop can physically produce
  is `-(DEINT_MAX - SYNC_STAGES - 1)`, i.e. `-4092` with the default
  two synchroniser stages.  `out_neg_sat` is therefore asserted at that
  reachable point, not at an unreachable `-4095`.  (If you would rather
  call only a clamped `-4095` "saturated", change `NEG_FS_MAG` — the
  flag is one constant.)  The edge suite passes with 1, 2 and 3 stages.

`out_over_range` and `out_zero_fault` are sticky over the run;
`out_valid` marks one record.  The FIFO record also carries per-sample
`over_range` / `neg_sat` bits.

## Group boundaries / stale-zero rule

`zero_cnt` is cleared on every group transition (both the normal calc→gap
and the zero-timeout→gap path) and re-measured in the next group's ZDE
phase.  A timed-out zero emits **no** record; the probe advances and its
next visit starts from a fresh zero.  Probe select (`probe_ch`),
reference config (`ref_cfg`) and the `ref_load` pulse only change on entry
to `S_GAP`; the testbenches assert this with a monitor.

## Parameter constraints

* `DEINT_MAX` must be <= 4095 (raw count is 12 bits) and fits `12'd4095`.
* `FIFO_DEPTH` must be a power of two and equal `1 << FIFO_AW`.
* `INT_CYCLES` must be <= 65535 (16-bit integration counter).
* `NUM_PROBES` must be a power of two and equal `1 << PROBE_W`.
* `SYNC_STAGES` >= 1; 1, 2 and 3 are all verified.

## Backpressure

The readout FIFO holds 16 records × 32 bits = 64 bytes
(`FIFO_DEPTH`/`FIFO_AW` parameters).  A new group is only started when
there is at least one free slot.  If the FIFO is full while a group is
running, that record still has room, and after it the controller parks in
`S_GAP` with `stall=1` until the host reads.  No record is ever silently
dropped.  Note the deliberate behavioural change from a drop-and-flag
design: if you *want* overrun records discarded and a sticky
`fifo_overflow` flag instead, that is a few lines in `S_GAP`.

Total storage: 16 × 32-bit FIFO + ~40 flops of counters/state, far below
the 3 KiB budget.

## Interface

| Signal | Dir | Width | Meaning |
|---|---|---|---|
| `clk`, `rst_n` | in | 1 | 48 MHz, async active-low reset |
| `enable` | in | 1 | run while high; low parks in IDLE |
| `cmp_in` | in | 1 | asynchronous comparator |
| `ref_cfg_in` | in | 2 | reference DAC setting, latched in gap |
| `fifo_rd` | in | 1 | host pop |
| `fifo_data` | out | 32 | `{3'b0, neg_sat, over, code[12:0], probe[1:0], raw[11:0]}` |
| `fifo_empty`, `fifo_full`, `fifo_level` | out | 1/1/5 | FIFO status |
| `probe_ch` | out | 2 | probe mux select |
| `ref_load` | out | 1 | one-cycle reference refresh, gap only |
| `ref_en` | out | 1 | reference applied to integrator |
| `az` | out | 1 | auto-zero / baseline select |
| `ref_cfg` | out | 2 | latched reference config |
| `out_valid` | out | 1 | one-cycle record strobe |
| `out_probe`, `out_raw`, `out_code` | out | 2/12/13 | probe, raw count, signed code |
| `out_over_range`, `out_neg_sat`, `out_zero_fault` | out | 1 | flags |
| `busy` | out | 1 | not idle |
| `stall` | out | 1 | gap held by full FIFO |

`out_code` is a 13-bit two's-complement signed value.

## Files

```
rtl/dual_slope_adc_ctrl.v   controller
tb/tb_functional.v          analog-model round robin, offset, over-range,
                            zero fault, backlog, timing monitors
tb/tb_edge.v                open-loop comparator: deadline-tick flip,
                            one-tick-late over-range, negative saturation,
                            zero-fault recovery, disable/restart
scripts/run_sim.sh          compile + run both suites
```

## Simulation

```
IVERS = /path/to/iverilog-codepath   # only if needed
IVERILOG_BASE=$IVERS ./scripts/run_sim.sh
```

Expected:

```
=== tb_functional ===
RESULT: PASS (379 checks)
=== tb_edge ===
RESULT: PASS (44 checks)
```

## Verification coverage

`tb_functional` (379 checks, behavioural analog model):

* round-robin across 4 probes, raw and offset-corrected codes;
* fixed integration measured tick-exactly (512) and `az`/`ref_en`
  never asserted together;
* zero larger than input code (negative signed result) and zero equal
  to the input (code 0);
* over-range when the signal cannot de-integrate by the deadline;
* zero phase stuck: group ends on schedule, emits no record, next visit
  re-measures zero;
* probe mux / ref config / `ref_load` confined to the inter-group gap;
* FIFO fills to 16, `stall` parks conversions, drain then auto-resume,
  no record lost.

`tb_edge` (44 checks, open-loop comparator): transition exactly on the
last allowed tick is in range; one tick later is over-range; negative
full scale; zero-fault recovery; `enable` low parks in IDLE and restarts.
Also passes with `SYNC_STAGES` = 1, 2, 3.

## Open assumptions to confirm before tape-out

* Comparator polarity is "flip relative to the level at the start of
  de-integration", not an absolute active-high level.  This is
  polarity-agnostic and tolerates either comparator convention.
* The reference polarity is implicit: `ref_en` drives the integrator back
  toward the comparator threshold.  The RTL does not model analog slope;
  the testbench does.
* `ref_cfg_in` is sampled only on gap entry, so host updates land at a
  group boundary.  If the reference must be refreshed *within* the
  reference config, widen `ref_cfg` and extend `GAP_CYCLES`.
