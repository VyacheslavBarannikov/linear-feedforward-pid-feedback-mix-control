# Linear Feedforward and Positional PI Fine-Trim Controller

> An integer-arithmetic composite control core: a static linear feedforward path establishes the nominal operating point, a gain-scheduled positional PI path trims the residual error, and direction-sensitive anti-windup keeps the integrator well behaved under actuator saturation.

## Contents

1. [Introduction](#1-introduction)
2. [Control Architecture](#2-control-architecture)
3. [Mathematical Formulation](#3-mathematical-formulation)
4. [Hardware Implementation](#4-hardware-implementation)
5. [Integration](#5-integration)
6. [Design Notes](#6-design-notes)
7. [Applicable Systems](#7-applicable-systems)

---

## 1. Introduction

A widely used structure in precision control combines **feedforward** and **feedback**:

- Feedforward reacts to a measurable input before the controlled variable deviates, supplying most of the required control effort so that the feedback loop only corrects modelling error and unmeasurable disturbances.
- Feedback eliminates steady-state error and guarantees tracking despite plant uncertainty.
- When plant gain depends on the operating point, fixed proportional–integral (PI) coefficients cannot maintain a consistent stability margin and transient shape. **Gain scheduling** scales the PI coefficients with the setpoint so that the effective loop gain stays nearly constant.

This repository extracts that composite law into two portable Verilog modules with plain integer arithmetic: `lin_ff_fb_pi.v` (control core) and `gain_schedule.v` (parameterized scheduling lookup). There is no Q-format, no transient overdrive term, no output ramping, and no vendor IP dependency.

---

## 2. Control Architecture

```mermaid
flowchart LR
    X["i_meas_input x"] --> FF["Linear feedforward<br/>u_ff = (K_ff * x >> s_ff) + B_ff"]
    R["i_reference r"] --> SCH["gain_schedule<br/>g(r)"]
    R --> ERR["e = r - y"]
    Y["i_meas_output y"] --> ERR
    SCH --> SCALE["Coefficient scaling<br/>Kp* = sat24(Kp * g)<br/>Ki* = sat24(Ki * g)"]
    ERR --> PI["Positional PI<br/>p = (Kp* * e) >>> s_pi<br/>di = (Ki* * e) >>> s_pi"]
    SCALE --> PI
    FF --> SUM["u = u_ff + u_pi"]
    PI --> SUM
    SUM --> SAT["Clamp to u_min .. u_max<br/>direction-sensitive hold"]
    SAT --> U["o_control u"]
    SAT -. "hold" .-> PI
```

**Figure 1.** Signal-flow architecture of the composite controller.

The loop executes once per `i_update` pulse. All input operands are captured at the update edge; the multi-cycle datapath then evaluates feedforward, coefficient scaling, proportional term, integral increment, and final saturation sequentially.

---

## 3. Mathematical Formulation

### 3.1 Composite Control Law

Let $x(k)$ be the measurable input, $y(k)$ the measured controlled variable, $r(k)$ the setpoint, and $u(k)$ the control output at cycle $k$. The controller implements

$$
u(k)=\mathrm{sat}_{\left[u_{\min}, u_{\max}\right]}\left[u_{\mathrm{ff}}(k)+u_{\mathrm{pi}}(k)\right]
\qquad\text{(1)}
$$

where $u_{\mathrm{ff}}$ is the feedforward base and $u_{\mathrm{pi}}$ is the positional PI fine-trim term. Because the integral state acts on $e(k)=r(k)-y(k)$ rather than accumulating the full actuator command, large setpoint transitions do not force the integrator to swing across the entire actuator range.

### 3.2 Linear Feedforward

The feedforward path is a static affine map of the measurable input:

$$
\tilde{u}_{\mathrm{ff}}(k)=\left(K_{\mathrm{ff}} x(k)\right)\gg s_{\mathrm{ff}}+B_{\mathrm{ff}},\qquad
u_{\mathrm{ff}}(k)=\mathrm{sat}_{\left[u_{\min}, u_{\max}\right]}\left[\tilde{u}_{\mathrm{ff}}(k)\right]
\qquad\text{(2)}
$$

$K_{\mathrm{ff}}$ is the integer slope, $B_{\mathrm{ff}}$ the integer offset, and $s_{\mathrm{ff}}$ (`FF_SHIFT`, default 0) an optional integer right shift. Clamping at this stage keeps the positional PI base inside the feasible actuator range. The map is purely static: no derivative of $x$ or slope limiter is used.

### 3.3 Why PI Coefficient Scaling Is Necessary

Consider a generic first-order plant with an operating-point-dependent static gain $G_p(r)$:

$$
y(k+1)=(1-\alpha) y(k)+\alpha G_p(r) u(k)
\qquad\text{(3)}
$$

With proportional feedback of effective gain $K_{p,\mathrm{eff}}$, the closed-loop pole is

$$
\lambda = 1-\alpha-\alpha G_p(r) K_{p,\mathrm{eff}}
\qquad\text{(4)}
$$

|                      |         |           |
| -------------------- | ------- | --------- |
| Stability requires $ | \lambda | <1$, i.e. |

$$
0 < \alpha G_p(r) K_{p,\mathrm{eff}} < 2-\alpha
\qquad\text{(5)}
$$

If $G_p$ varies by a factor of several across the operating range, a fixed $K_{p,\mathrm{eff}}$ cannot satisfy (5) everywhere:

- At **high plant gain**, $\alpha G_p K_{p,\mathrm{eff}}$ exceeds the upper bound: the loop becomes underdamped, oscillates, and hits actuator limits (limit cycling).
- At **low plant gain**, the loop is sluggish: feedforward modelling error decays slowly and leaves a significant steady-state residual.

Introducing a scheduling function $g(r)\propto 1/G_p(r)$ and scaling both PI coefficients,

$$
K_p^{*}(k)=\mathrm{sat}_{24}\left[K_p g(r(k))\right],\qquad
K_i^{*}(k)=\mathrm{sat}_{24}\left[K_i g(r(k))\right]
\qquad\text{(6)}
$$

yields an approximately constant effective loop gain $\alpha G_p(r) K_p g(r)$ and a nearly constant integral authority $\alpha G_p(r) K_i g(r)$. Proportional bandwidth and integral action therefore remain uniform across operating points.

`gain_schedule.v` realizes $g(r)$ as a piecewise-constant function of $N$ ascending integer thresholds $\theta_0<\cdots<\theta_{N-1}$ and $N+1$ integer coefficients $g_0,\dots,g_N$:

$$
g(r)=g_0+\sum_{j=0}^{N-1}\left(g_{j+1}-g_j\right)\mathbf{1}\left[r\ge\theta_j\right]
\qquad\text{(7)}
$$

The threshold and coefficient vectors are packed parameters `THRESH` and `FACTOR`; the module contains no fixed operating-point constants. Scaling products saturate at 24 bits (`24'hFFFFFF`) instead of wrapping, preventing a large coefficient from folding into a small or negative value after overflow.

### 3.4 Positional PI and Anti-Windup

With $e(k)=r(k)-y(k)$, the PI path computes

$$
p(k)=\left(K_p^{*} e(k)\right)\ggg s_{\mathrm{pi}},\qquad
\Delta I(k)=\left(K_i^{*} e(k)\right)\ggg s_{\mathrm{pi}}
\qquad\text{(8)}
$$

$$
I(k)=\mathrm{clip}_{\left[-I_{\max}, I_{\max}\right]}\left[I(k-1)+\Delta I(k)\right],\qquad
u_{\mathrm{pi}}(k)=p(k)+I(k)
\qquad\text{(9)}
$$

where $\ggg$ is arithmetic right shift, $s_{\mathrm{pi}}$ (`PI_SHIFT`, default 0) is an optional integer scaling shift, and $I_{\max}$ (`I_ACC_MAX`, default 16383) bounds the integral within the full control range.

When the actuator saturates, continuing to integrate an error that cannot be reduced produces **integrator windup**: the accumulator grows far beyond the range needed for normal operation, causing large overshoot and slow recovery once the error reverses. The update logic is summarized below.

```mermaid
flowchart TD
    A["u_raw = u_ff + p + I(k-1)"] --> B{"i_clear = 1<br/>or Ki* = 0?"}
    B -- yes --> C["I(k) = 0"]
    B -- no --> H{"i_hold = 1?"}
    H -- yes --> F["I(k) = I(k-1)"]
    H -- no --> S{"u_raw > u_max and e > 0<br/>or u_raw < u_min and e < 0?"}
    S -- yes --> F
    S -- no --> U["I(k) = clip(I(k-1) + di, -I_max, I_max)"]
    C --> OUT["u = clamp(u_raw, u_min, u_max)"]
    F --> OUT
    U --> OUT
```

**Figure 2.** Integral update and direction-sensitive anti-windup decision flow.

Three complementary safeguards are applied:

1. **Direction-sensitive freeze** — integration is suspended only when saturation and error push in the same direction; if the error reverses, the integral resumes immediately, giving fast exit from saturation.
2. **External hold** — `i_hold` unconditionally freezes the accumulator.
3. **Reset policy** — `i_clear` or $K_i^{*}=0$ clears the accumulator so that disabling the integral path cannot leave a stale bias in the output.

---

## 4. Hardware Implementation

### 4.1 Datapath FSM

Four multiplication stages share a time-multiplexed FSM. Operands are registered before every multiplier so that input ports never drive a DSP input through combinational logic:

```mermaid
flowchart LR
    IDLE["IDLE<br/>capture inputs"] --> FF["FF_CAL<br/>L cycles"]
    FF --> FFC["FF_CLAMP<br/>1 cycle"]
    FFC --> SC["SCALE_CAL<br/>L cycles"]
    SC --> PL["PID_P_LATCH<br/>1 cycle"]
    PL --> PC["PID_P_CAL<br/>L cycles"]
    PC --> IL["PID_I_LATCH<br/>1 cycle"]
    IL --> IC["PID_I_CAL<br/>L cycles"]
    IC --> OUT["PID_OUT<br/>1 cycle, o_done"]
    OUT --> IDLE
```

**Figure 3.** Control FSM; each `L`-cycle state waits for the registered multiplier pipeline.

| State                               | Operation                                             | Cycles   |
| ----------------------------------- | ----------------------------------------------------- | -------- |
| `FSM_IDLE`                          | capture input operands on `i_update`                  | external |
| `FSM_FF_CAL`                        | unsigned feedforward multiply $K_{\mathrm{ff}}x$      | $L$      |
| `FSM_FF_CLAMP`                      | clamp $u_{\mathrm{ff}}$, load $K_p$, $K_i$ operands   | 1        |
| `FSM_SCALE_CAL`                     | parallel unsigned scaling multiplies $K_p g$, $K_i g$ | $L$      |
| `FSM_PID_P_LATCH` / `FSM_PID_P_CAL` | load operands, signed multiply $K_p^{*}e$             | $1+L$    |
| `FSM_PID_I_LATCH` / `FSM_PID_I_CAL` | load operands, signed multiply $K_i^{*}e$             | $1+L$    |
| `FSM_PID_OUT`                       | integral clamp/update, output synthesis, `o_done`     | 1        |

$L=$ `MULT_LATENCY` (default 4) must match the register pipeline latency inferred for the multipliers. Total latency is $4L+4$ clocks (default 20), and the minimum spacing between `i_update` pulses is $4L+5$ clocks. All multipliers are inferred from RTL `*` operators; no vendor IP is required.


### 4.2 Integer Word Lengths

| Signal | Width | Meaning |
|---|---|---|
| `i_meas_input`, `i_reference`, `i_meas_output` | 22-bit unsigned | measurable input, setpoint, measured output |
| `i_ff_gain`, `i_ff_offset` | 24 / 16-bit unsigned | feedforward slope and offset |
| `i_Kp`, `i_Ki` | 16-bit unsigned | PI tuning coefficients |
| `i_scale_factor`, `o_factor` | 24-bit unsigned | scheduling scaling factor |
| `i_ctrl_min`, `i_ctrl_max`, `o_control`, `o_ff_base` | 14-bit unsigned | control bounds, output, feedforward base |
| `rv_error` | 23-bit signed | tracking error |
| `o_pid_correction` | 33-bit signed | positional PI correction (debug) |
| `rv_i_acc` | 48-bit signed | integral accumulator |

PI products use the full 48-bit signed width before arithmetic right shift. Scaling products saturate at 24 bits; the PI correction and final control output are saturating-clamped to prevent wraparound.

---

## 5. Integration

```text
i_reference ──> gain_schedule ──> i_scale_factor ──┐
                                                   ├──> lin_ff_fb_pi ──> o_control
i_meas_input, i_meas_output, i_Kp, i_Ki, ... ──────┘
```

`gain_schedule` is purely combinational, so its output can be captured together with the other operands at the `i_update` edge. If scheduling is implemented elsewhere, drive `i_scale_factor` directly and omit `gain_schedule`. See `INTRO.md` for the port table, parameter defaults, and a minimal instantiation template.

---

## 6. Design Notes

- The reference implementation used fractional Q-formats tied to a specific physical plant. This version uses plain integer arithmetic throughout; any desired fractional coefficient resolution is obtained by integer coefficient scaling plus `FF_SHIFT` / `PI_SHIFT`.
- Transient slope compensation, gain-dependent feedforward caps, output ramping, and open-loop settling delays are removed; the feedforward path is a pure static affine map.
- The fixed scheduling table is replaced by parameterized thresholds and coefficients.
- Vendor multiplier IP instances are replaced by portable RTL inference with parameterized latency.
- PI products retain the full signed 48-bit width before shifting, eliminating the sign-bit truncation present in the 47-bit slice of the reference implementation.

---

## 7. Applicable Systems

### 7.1 Applicability Criteria

The composite law (1)–(9) is intended for single-input single-output (SISO), sampled-data control loops that satisfy most of the following conditions:

1. **Measurable feedforward input** — a dominant disturbance or command variable $x(k)$ is available before its effect appears in $y(k)$, and its static influence on the actuator command is approximately affine, $u_{\mathrm{ff}}=K_{\mathrm{ff}}x+B_{\mathrm{ff}}$.
2. **Operating-point-dependent gain** — the plant static gain $G_p(r)$ varies appreciably across the setpoint range, so fixed PI coefficients cannot satisfy (5) everywhere. This is the condition that motivates $g(r)\propto 1/G_p(r)$.
3. **Actuator saturation** — $u(k)$ is bounded by $[u_{\min},u_{\max}]$, making direction-sensitive anti-windup necessary.
4. **Moderate bandwidth** — the control cycle rate is fast enough relative to the plant time constant, and one multiply-based FSM cycle (default 20 clocks) fits within the sampling interval.
5. **Zero steady-state error requirement** — an integral action is needed to remove residual feedforward model error.

### 7.2 Typical System Classes

| System class | Measurable input $x$ | Setpoint $r$ / output $y$ | Control $u$ | Why scaling helps |
|---|---|---|---|---|
| Optical or RF power regulation | Input power or drive command | Target / measured output power | Source drive level | Conversion efficiency compresses as output power rises |
| Switched-mode power supply | Load current or input voltage | Target / measured output voltage | Duty cycle or current reference | Loop gain shifts with load and line operating point |
| Motor speed or torque control | Load torque estimate or command | Target / measured speed or torque | Drive current or voltage | Motor and load gain vary with speed and load |
| Current-source driver with nonlinear load | Command or sensed supply level | Target / measured current | Driver code or reference voltage | Load impedance changes effective plant gain |
| Thermal or process loop | Ambient or inflow measurement | Target / measured temperature or flow | Heater or valve command | Process gain falls as the operating point rises |

### 7.3 Integration Pattern

For a target plant, the designer supplies four groups of parameters:

- **Feedforward map**: fit $K_{\mathrm{ff}}$, $B_{\mathrm{ff}}$, and `FF_SHIFT` so that $u_{\mathrm{ff}}$ approximates the nominal steady-state command.
- **Schedule table**: populate `THRESH` and `FACTOR` in `gain_schedule` with integer approximations of $1024\cdot g(r)\propto 1/G_p(r)$.
- **PI tuning**: choose integer `i_Kp`, `i_Ki`, `PI_SHIFT`, and `I_ACC_MAX` such that (5) holds with margin at every scheduled segment.
- **Bounds and timing**: set `i_ctrl_min`, `i_ctrl_max` to the actuator limits and set `MULT_LATENCY` to the inferred multiplier pipeline depth.

### 7.4 When This Structure Is Not Sufficient

- The dominant disturbance is not measurable: pure feedback or disturbance-observer-based control is required; the feedforward path adds no benefit.
- The static nonlinearity is strongly asymmetric or hysteretic: a single affine feedforward map and a scalar schedule $g(r)$ may not cover the full range, and nonlinear or model-based feedforward is needed.
- The sampling interval is shorter than $4L+5$ clocks at the target clock frequency: the FSM cannot complete one control cycle in time, and a parallel/pipelined datapath or higher clock is required.
- **Derivative action is required**: this core implements positional PI only; a D term is intentionally omitted. In a feedforward-plus-feedback architecture, adding a derivative term to the feedback error or the measured output is prone to uncontrollable consequences in practice:
  - **Open-loop oscillation** — feedforward changes the command faster than the plant can respond; differentiating that fast transient injects a large leading control kick, which excites the plant against the feedforward path and can sustain oscillation rather than damping it.
  - **High-frequency jitter that fails to converge** — derivative action amplifies quantization and sample-to-sample measurement noise; with integer arithmetic and a finite update rate this produces persistent high-frequency chatter around the setpoint instead of smooth settling.
  - **Inaccurate final settled value** — the derivative term vanishes once the error becomes constant, so it cannot improve steady-state accuracy; its transient kicks can instead push the actuator into saturation and perturb the integral state, leaving an offset or slow drift in the final value.

  For this class of composite loop, derivative action should be avoided. If faster disturbance rejection is needed, refine the affine feedforward model or increase the sampling rate rather than adding a D term.
