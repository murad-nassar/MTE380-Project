# Fixing setpoint-change saturation & overshoot in `version_a_linear.html`

## Summary

Moving the target setpoint `x_d` — especially by a large distance, or while
the simulation was paused — reliably drove the controller into saturation
(`|θ| > 20°`) and produced overshoot that got worse the farther the setpoint
moved. Five targeted fixes to the control loop in `physicsStep()` resolve
this without changing the documented baseline PID gains
(`Kp≈8.67, Ki≈18.26, Kd≈1.94`) or the `θ_max = 20°` actuator limit.

All changes are in `version_a_linear.html`, inside `physicsStep()` and the
constants just above it.

## The problem

Baseline gains give a proportional term that saturates for any tracked error
beyond `θ_max / Kp ≈ 0.349 / 8.67 ≈ 4 cm`. Since the ramp is 1 m long, almost
any real setpoint change exceeds that — so the original implementation
(instant setpoint step, derivative-of-error, unclamped integral, no actuator
dynamics) saturated on nearly every interaction, and large jumps rang through
several overshoot/re-saturation cycles before settling.

## Root causes, and the fix for each

### 1. Derivative kick
**Cause:** the derivative term was computed as `d(x_d − x)/dt`. Since `x_d`
jumps instantly on a setpoint change (it has no "measured" rate), this
produced a huge spurious spike — a 5 cm setpoint move alone could add
~19 rad to the commanded angle for one step.

**Fix:** differentiate the *measured position* instead of the error:
```js
const dedt = -state.v;
```
Identical to the old formula whenever `x_d` is constant, but stays finite the
instant `x_d` changes.

### 2. Proportional saturation on large steps
**Cause:** an instant step in `x_d` produces a large tracked error
immediately, and the P-term alone exceeds `θ_max` for any error > ~4 cm —
inherent to these gains vs. a 1 m ramp, not a bug.

**Fix:** feed the controller a *ramped* reference (`state.xdRamped`) instead
of the raw target, updated each physics step by exponential smoothing toward
`x_d` (time constant `xdRampTau = 0.5s`). The displayed flag/target still
jumps immediately; only what the controller tracks is smoothed.

### 3. Integral windup on larger separations
**Cause:** the integral term kept accumulating while saturated. The longer a
step stayed saturated (i.e. the farther the setpoint moved), the more it
over-accumulated, driving extra overshoot/re-saturation cycles once the ball
caught up.

**Fix:** conditional-integration anti-windup — freeze the integral term
whenever the command is currently saturated *and* still pushing further in
that direction:
```js
if (commandSaturated && Math.sign(rawTheta) === Math.sign(e)) {
  integralCandidate = state.integralE; // don't accumulate further
}
```

### 4. Setpoint ramp got *faster*, not slower, for big jumps
**Cause:** plain exponential smoothing moves at a rate proportional to
remaining distance (`Δ/τ`) — so paradoxically, the ramped reference moved
*fastest* right after the biggest jumps (worst case: pausing, then dragging
the target to the far end while the ball sits still). This directly
undermined fix #2 for exactly the cases it mattered most.

**Fix:** cap the ramp's per-step movement to a fixed maximum speed
(`maxXdRate = 0.5 m/s`), on top of the existing exponential smoothing:
```js
const xdDelta = clamp((state.xd - state.xdRamped) * rampAlpha, -maxXdDelta, maxXdDelta);
state.xdRamped += xdDelta;
```
Small corrections behave as before (never near the cap); large jumps now
ramp at a constant, bounded speed instead of an initial speed spike.

### 5. Actuator (angle) rate limit
**Addition (not a bug fix):** even a correctly-saturation-limited command was
still applied to the ball *instantly*, i.e. the ramp could snap straight to
20° in one step. Real actuators can't move that fast.

**Fix:** rate-limit the *applied* angle toward the saturation-clamped command
(`thetaSlewRate = 3.0 rad/s`, ≈0.23 s for a full ±20° sweep):
```js
const maxThetaDelta = thetaSlewRate * dt;
state.thetaActual = clamp(satTheta, state.thetaActual - maxThetaDelta, state.thetaActual + maxThetaDelta);
```
This softens the acceleration spike behind the initial overshoot.

### 6. Saturation banner accuracy (side effect of fix #5)
**Cause:** once the applied angle has its own lag (fix #5), the *raw command*
can drop back under `θ_max` while the *actual* angle is still pinned near the
limit, still fully affecting the ball. The banner, driven only by the raw
command, was disappearing while the physical effect was still ongoing.

**Fix:** the saturation flag now considers both the raw command *and* whether
the applied angle is still sitting at the limit:
```js
const angleAtLimit = Math.abs(state.thetaActual) >= thetaMaxRad - 1e-6;
state.saturated = commandSaturated || angleAtLimit;
```

## What did *not* change

- The documented baseline gains (`Kp≈8.67, Ki≈18.26, Kd≈1.94`) and pole
  placement formulas.
- `θ_max = 20°` (the documented actuator/model limit).
- The plant model (`ẍ = coeff·g·sinθ`).

## Known remaining limitation

A full end-to-end setpoint jump (0 → 1 m) — the theoretical worst case,
easiest to trigger by pausing, moving the setpoint to the far end, then
resuming — can still briefly touch saturation. Eliminating that entirely
would require either slowing the setpoint ramp/actuator further (at the cost
of responsiveness on ordinary moves) or weakening the gains below the
lecture-notes baseline. Current tuning (`xdRampTau=0.5s`, `maxXdRate=0.5 m/s`,
`thetaSlewRate=3.0 rad/s`) was chosen as a balance; these three constants are
the knobs to revisit if a stricter no-saturation guarantee is ever needed.
