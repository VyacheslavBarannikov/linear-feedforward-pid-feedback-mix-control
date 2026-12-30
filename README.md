# lin_ff_fb_pi — Quick Reference

![Language](https://img.shields.io/badge/language-Verilog-5CA2D9)
![Arithmetic](https://img.shields.io/badge/arithmetic-integer-brightgreen)
![IP dependency](https://img.shields.io/badge/IP--dependency-none-lightgrey)
![Docs](https://img.shields.io/badge/docs-README.md-blueviolet)

Integer linear-feedforward + gain-scheduled positional PI controller with direction-sensitive anti-windup. Portable RTL, no Q-format, no vendor IP, no `$signed`.

**Keywords**: feedforward, linear FF, positional PI, feedback fine-trim, gain scheduling, coefficient scaling, anti-windup, integer control, DSP48, Verilog, FSM.

## Features

- Static affine feedforward `u_ff = (K_ff * x >> FF_SHIFT) + B_ff`, clamped to `[u_min, u_max]`.
- PI coefficient scaling `Kp* = sat24(Kp * g)`, `Ki* = sat24(Ki * g)` from a parameterized piecewise-constant schedule.
- Positional PI `u_pi = (Kp* * e >> PI_SHIFT) + I` with clamped integral accumulator.
- Direction-sensitive integral freeze on saturation + external `i_hold` + `i_clear` / `Ki*==0` reset.
- Pure RTL `*` multipliers with a parameterized pipeline latency (`MULT_LATENCY`); full-width 48-bit signed PI products.

## Repository Layout

```text
.
├── lin_ff_fb_pi.v            # core controller (FSM + datapath)
├── gain_schedule.v           # optional parameterized gain-scheduling LUT
├── README.md                 # theory, Mermaid diagrams, and quantitative evaluation
└── INTRO.md                  # this quick reference
```

## Quick Start

```verilog
gain_schedule #(
    .N_SEG  (2),
    .THRESH ({22'd16000, 22'd160000}),
    .FACTOR ({24'd4, 24'd48, 24'd512})
) u_sched (
    .i_ref    (i_reference),
    .o_factor (w_scale)
);

lin_ff_fb_pi #(.MULT_LATENCY(4)) u_ctrl (
    .i_sys_clk        (i_sys_clk),
    .i_rst_n          (i_rst_n),
    .i_update         (i_update),
    .i_clear          (i_clear),
    .i_hold           (i_hold),
    .i_meas_input     (i_meas_input),
    .i_reference      (i_reference),
    .i_meas_output    (i_meas_output),
    .i_ff_gain        (i_ff_gain),
    .i_ff_offset      (i_ff_offset),
    .i_Kp             (i_Kp),
    .i_Ki             (i_Ki),
    .i_scale_factor   (w_scale),
    .i_ctrl_min       (i_ctrl_min),
    .i_ctrl_max       (i_ctrl_max),
    .o_done           (o_done),
    .o_sat_high       (o_sat_high),
    .o_sat_low        (o_sat_low),
    .o_control        (o_control),
    .o_ff_base        (),
    .o_pid_correction ()
);
```

Drive `i_update` high for one clock when new integer samples are stable. `o_done` pulses when `o_control` is valid. If scheduling is done externally, tie `i_scale_factor` and omit `gain_schedule`.

## Algorithm at a Glance

```text
u_ff  = sat[ (K_ff * x >> FF_SHIFT) + B_ff , ctrl_min , ctrl_max ]
Kp*   = sat24( Kp * scale_factor ) ;  Ki* = sat24( Ki * scale_factor )
e     = reference - meas_output
p     = (Kp* * e) >>> PI_SHIFT
di    = (Ki* * e) >>> PI_SHIFT
I     = clip(I + di, -I_ACC_MAX, +I_ACC_MAX)   // clear / Ki*==0 resets; directional saturation freezes
u_pi  = p + I
u     = sat[ u_ff + u_pi , ctrl_min , ctrl_max ]
```

## Ports

| Port | Dir | Width | Description |
|---|---|---|---|
| `i_sys_clk`, `i_rst_n` | in | 1 | clock / async active-low reset |
| `i_update` | in | 1 | start one control cycle (IDLE only) |
| `i_clear` | in | 1 | clear integral accumulator |
| `i_hold` | in | 1 | freeze integral accumulator |
| `i_meas_input` | in | 22 unsigned | feedforward measurable input |
| `i_reference` | in | 22 unsigned | setpoint (also schedule index) |
| `i_meas_output` | in | 22 unsigned | measured controlled variable |
| `i_ff_gain`, `i_ff_offset` | in | 24 / 16 unsigned | feedforward slope / offset |
| `i_Kp`, `i_Ki` | in | 16 / 16 unsigned | PI tuning coefficients |
| `i_scale_factor` | in | 24 unsigned | scheduled scaling factor |
| `i_ctrl_min`, `i_ctrl_max` | in | 14 / 14 unsigned | control lower / upper bound |
| `o_done` | out | 1 | one-cycle completion pulse |
| `o_control` | out | 14 unsigned | control output |
| `o_sat_high`, `o_sat_low` | out | 1 / 1 | upper / lower saturation flags |
| `o_ff_base` | out | 14 unsigned | debug: clamped feedforward base |
| `o_pid_correction` | out | 33 signed | debug: positional PI correction |

## Parameters

| Parameter | Default | Description |
|---|---|---|
| `MULT_LATENCY` | 4 | inferred multiplier register latency; use 1 for non-pipelined inference |
| `FF_SHIFT` | 0 | optional integer right shift on `K_ff * x` |
| `PI_SHIFT` | 0 | optional integer right shift on P and I products |
| `I_ACC_MAX` | 16383 | integral accumulator clamp magnitude |

`gain_schedule` parameters: `N_SEG` (threshold count), `REF_W=22`, `FACTOR_W=24`, `THRESH` (packed ascending integer thresholds, `N_SEG` entries), `FACTOR` (packed integer coefficients, `N_SEG+1` entries). Default `FACTOR` is all ones (unity scaling).

## Timing and Implementation Notes

- Cycle latency: `4 * MULT_LATENCY + 4` clocks (default 20); minimum `i_update` spacing: `4 * MULT_LATENCY + 5` clocks.
- Inferred DSP48 multipliers; no vendor IP, no `$signed`, no transient overdrive, no output ramping.
- Inputs are captured at the `i_update` edge and must be stable on that cycle.
- `i_ctrl_min <= i_ctrl_max` is required; assert `i_clear` on setpoint or operating-point jumps.

<details>
<summary>Further reading</summary>

See `README.md` for the control-law derivation, stability condition for gain scheduling, Mermaid architecture / anti-windup / FSM diagrams, and quantitative comparison tables.

</details>
