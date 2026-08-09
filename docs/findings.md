# Phase 0 verification findings

Source: `version_a_linear.html`, Tasks 1–5. All figures on this page were
recomputed directly from the shipped code for this document (default state:
$K_p=8.67$, $K_i=18.26$, $K_d=1.94$, $K=\tfrac{5}{7}g\approx7.007$,
$\theta_{max}=20°$), not copied from memory or from prior chat summaries.
Anything not re-verifiable from the repo is called out explicitly in
[Open questions](#open-questions).

Audience: instructor now, adapted into Phase 2 theory pages later. Kept
technical and numeric on purpose.

---

## Finding 1 — The dominant-pole prediction understates overshoot

The Analytics panel's predicted $\%OS$ comes from the dominant complex pole
pair alone. For the default design ($\zeta=0.7$, $\omega_n=4\text{ rad/s}$,
$p_1=8\text{ rad/s}$):

| | %OS |
|---|---|
| Predicted (dominant pole pair, $\zeta=0.7$) | $4.60\%$ |
| Measured (nonlinear sim, Textbook mode, 3 cm IC offset) | $31.26\%$ |
| Linear reference model ($\ddot x = K\theta$ exactly, same scenario) | $31.22\%$ |

The linear reference model has **no saturation and no** $\sin\theta$
**nonlinearity** — it is the literal linearized plant integrated directly.
That it lands at $31.22\%$, essentially matching the full nonlinear
simulation's $31.26\%$, is the whole finding: **the 26.6-point gap between
predicted and measured is caused by the closed-loop zeros the PID controller
introduces, not by saturation and not by nonlinearity.**

The zeros come from the numerator of the PID controller, $K_d s^2 + K_p s +
K_i$. Solving $K_d s^2+K_p s+K_i=0$ for the shipped gains:

$$1.94\,s^2 + 8.67\,s + 18.26 = 0 \implies s = -2.2345 \pm j2.1022$$

magnitude $|z| = 3.068$. The dominant closed-loop poles, solved from the full
characteristic equation $s^3+KK_ds^2+KK_ps+KK_i=0$ with the *actual* (rounded)
gains:

$$s \in \{-7.998,\ -2.798 \pm j2.858\}$$

giving $\omega_n = 4.000$, $\zeta=0.700$ for the dominant pair (confirming the
rounded gains reproduce the design target closely) and pole magnitude
$|p|=\omega_n=4.000$.

**The zeros ($|z|=3.068$) are slower than the dominant poles
($|p|=4.000$).** A zero slower than the dominant poles pulls the response
away from pure second-order behavior and inflates overshoot beyond the
textbook $\zeta$-only estimate — exactly what's observed. This is standard
control theory (a real LHP zero close to and slower than the dominant poles
adds a "kick" to the transient), not a modeling error.

---

## Finding 2 — The nonlinear residual is exactly the small-angle gap

Comparing the full nonlinear simulation against the linear reference model
($\ddot x = K\theta$, no $\sin$) across three IC offsets, same gains, same
discretization:

| Offset | $\max\lvert\Delta x\rvert$ (nonlinear vs. linear) |
|---|---|
| 3 cm | $3.1587\times10^{-5}$ |
| 3 mm | $3.1422\times10^{-8}$ |
| 0.3 mm | $3.1420\times10^{-11}$ |

Ratios: $3.1587\text{e-}5 / 3.1422\text{e-}8 = 1005.2$, and
$3.1422\text{e-}8/3.1420\text{e-}11=1000.1$ — both within $0.6\%$ of the
$1000\times$ ($10^3$) scaling predicted for a $10\times$ reduction in offset.

This cubic scaling follows directly from the small-angle expansion
$\sin\theta \approx \theta - \theta^3/6$: since $\theta$ scales linearly with
the step offset, the leading-order error term scales as $\theta^3$, i.e. as
the cube of the offset.

**What this proves:** there is no implementation difference between the
simulator's Textbook mode and eq. (18) of `AT00001.md` beyond the presence of
$\sin\theta$ itself. If there were a bug — a missing term, wrong sign, extra
factor — the residual would not shrink cleanly as $\text{offset}^3$; it would
scale linearly, stay flat, or scale some other way entirely. Cubic scaling to
three significant figures across two decades of offset is strong evidence the
two formulations agree exactly in the small-angle limit.

---

## Finding 3 — The derivative kick

Textbook mode implements eq. (18) literally: raw setpoint (no ramp),
derivative **on error** (finite difference, not on measurement), unbounded
integral (no anti-windup), instant actuation (no slew limit). Saturation
(§6) is the only limit still applied.

Scenario: settle at $x_d=0.2\text{m}$, then step to $x_d=0.6\text{m}$
(mirroring a live setpoint change, i.e. $e_{prev}$ is *not* artificially
reset — see the `setXd` policy below).

| Mode | Peak raw $\lvert u\rvert$ before clamping |
|---|---|
| Textbook | $158.70\text{ rad}$ ($9093°$) |
| Practical (all 4 refinements on) | $0.288\text{ rad}$ ($16.5°$) |

against a $\pm20°$ actuator limit — Textbook's raw command overshoots the
physical limit by roughly $450\times$.

Decomposition of the Textbook peak, at the instant of the step
($\Delta x_d = 0.4\text{m}$, $\text{DT\_CTRL}=0.005\text{s}$):

$$
u \approx \underbrace{K_d\frac{\Delta x_d}{\text{DT\_CTRL}}}_{\text{derivative term}} + \underbrace{K_p\,\Delta x_d}_{\text{proportional term}} = \frac{1.94 \times 0.4}{0.005} + 8.67\times0.4 = 155.20 + 3.47 = 158.67\text{ rad}
$$

matching the simulated $158.70$ to within the two-term approximation's own
error (it ignores the small integral contribution accumulated by that tick).
The derivative term dominates by two orders of magnitude — this **is** the
derivative kick: a finite-difference derivative reacting to an instantaneous
setpoint step, not a bug.

Once saturated, $\theta$ doesn't recover immediately: within the response's
active saturation window (t = 0.005s to 2.325s after the step, 464
controller ticks), $\theta$ was pinned at exactly $\pm\theta_{max}$ for
**444 of those 464 ticks** (96%) — the remaining ticks are brief moments
where the (unbounded, Textbook-mode) integral term's sign transiently pulled
the raw command back under the limit before saturating again.

---

## Finding 4 — The kick worsens with faster sampling

The derivative term in Finding 3's decomposition, $K_d\,\Delta x_d /
\text{DT\_CTRL}$, is **inversely proportional to the controller period**. A
*faster* controller doesn't soften the kick — it sharpens it, because the
same finite step $\Delta x_d$ gets divided by a smaller $\Delta t$.

Same scenario (settle at 0.2, step to 0.6, Textbook mode), computed at a 1kHz
controller instead of 200Hz (both plant and controller stepped at 1ms for
this comparison, i.e. no zero-order hold gap):

| Controller rate | Peak raw $\lvert u\rvert$ |
|---|---|
| 200 Hz (DT_CTRL = 0.005s, shipped) | $158.70\text{ rad}$ |
| 1000 Hz (DT_CTRL = 0.001s) | $779.48\text{ rad}$ |

Ratio: $779.48 / 158.70 = 4.91$, close to the $5\times$ predicted from the
DT_CTRL ratio ($0.005/0.001=5$) — not exact, because the proportional term
($K_p\Delta x_d=3.47$, scale-invariant with sample rate) doesn't scale, only
the derivative term does:

$$\frac{K_d\Delta x_d/0.001 + K_p\Delta x_d}{K_d\Delta x_d/0.005 + K_p\Delta x_d} = \frac{776.00+3.47}{155.20+3.47} = 4.91$$

**This is counterintuitive and worth building a demonstration around.**
Intuition says a faster controller should track better; for a derivative
term reacting to an instantaneous setpoint step, faster sampling makes the
transient spike *larger*, not smaller. In the continuous-time limit
($\text{DT\_CTRL}\to0$), an instantaneous step in $x_d$ produces a literal
Dirac impulse in the ideal derivative — finite-difference approximations to
$\dot e$ don't converge to something bounded as the sample rate increases,
they diverge for a discontinuous input. A future controller-sample-rate
slider (with a fixed-magnitude setpoint step) would make this directly
visible: turning the rate *up* makes the spike worse.

---

## Verification methodology

Tasks 1–5 were verified with a **script harness**, not a browser — this
environment has no headless browser or Node.js available, only Windows
Script Host (`cscript`, JScript/ES3). The harness is a **second, independent
implementation** of the physics and controller logic, hand-ported from the
shipped `<script>` block and run standalone.

This has a real cost: a second implementation can itself be wrong, and it
was, three times during Phase 0:

1. **Task 1, Check 5 (mid-run flag toggles):** measured `thetaActual` where
   the check needed `thetaCmd` — `thetaActual` is slew-limited and cannot
   show a discontinuity by construction, so every toggle test trivially
   "passed" with zero delta regardless of whether the underlying controller
   logic was actually continuous.
2. **Task 4, Checks 2/3 (Practical-mode step response):** the harness's
   `newState(...)` helper seeded `xdRamped` already equal to the target,
   bypassing the setpoint ramp before the run even started — inflating
   measured overshoot for a full-step Practical-mode scenario well above
   what the real app produces.
3. **Task 1, Check 1 (speed invariance):** the harness logged samples once
   per simulated wall-clock frame instead of immediately after each plant
   tick, so higher playback speeds (which batch more physics steps per
   frame) mis-attributed a frame's end-of-batch state to earlier nominal
   log timestamps — producing spurious ~1–3% "speed-dependent" differences
   that were actually a logging artifact, not a physics one.

All three were caught by comparing harness output against expected physical
behavior, not by any automated cross-check against the real file. The
planned Phase 2 core extraction (pulling the physics/controller into
importable modules) exists specifically so the harness can **import the
shipped modules directly** instead of re-implementing them — these three
incidents are the concrete justification for that refactor, not a
hypothetical one.

---

## Open questions

Deferred or unverified items from Phase 0:

- **No browser-based visual verification exists for Tasks 1–5.** Every claim
  in this document and in the Task 1–5 commit messages was checked via the
  script harness above, or via direct code-path/DOM inspection. No
  screenshot, click-through, or rendered-page check has been performed on
  any of them.
- **Chart.js rendering performance at 600 points × the position/angle charts
  is unconfirmed.** Reasoned to be fine (small dataset by Chart.js standards,
  `animation:false`, `pointRadius:0`, `update('none')`) in the Task 1
  sampling-rate correction, but never measured.
- **Task 4's %OS/rise-time/settling-time formulas have not been checked
  against an independent reference implementation** (e.g. a control-systems
  library) — only against the linear/nonlinear harness comparison in
  Finding 2, which validates the *plant* simulation, not the *metric
  extraction* logic (peak detection, 10–90% crossing, 2% band) itself.
- **The three harness bugs above are specific to this harness's
  implementation choices** (JS closures re-derived by hand) — there's no
  guarantee a fourth doesn't exist undiscovered in a code path Phase 0
  didn't happen to stress-test.
