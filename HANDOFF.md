# Project Handoff — Ball on an Inclined Plane Simulator

**Purpose of this file:** you (a new AI agent, or a human) are picking this
project up without access to the chat history that produced it. This
document is the substitute for that history — read it before touching code.

Written at commit `f04b91d` ("Add docs/findings.md — Phase 0 verification
results"), branch `main`, remote
`https://github.com/murad-nassar/MTE380-Project.git`.

---

## 1. What this project is

An interactive, single-file HTML/JS simulator of a ball rolling on a
tiltable ramp under PID control, built directly from the lecture notes in
`AT00001.md` ("Ball on an Inclined Plane: Dynamics, Rolling Motion, and PID
Control"). **Read `AT00001.md` first** — it's the ground-truth spec every
formula in the code traces back to (plant derivation, rolling-without-
slipping dynamics, PID law, pole-placement gain formulas, %OS/t_r/t_s
estimates).

Core physics: a sphere/shell/block rolls without slipping on a ramp whose
tilt angle $\theta(t)$ is the control input. A PID controller (tuned via
pole placement) drives the ball to a target position $x_d$. The plant
linearizes to a double integrator $\ddot x = K\theta$, $K=\frac{5}{7}g$ for
a solid sphere — open-loop unstable, which is the whole point of the
exercise.

The tool is explicitly **educational**: several features exist specifically
to make theory-vs-practice gaps *visible* rather than paper over them (see
§4 below — Textbook mode, the model-mismatch banner, predicted-vs-measured
analytics).

---

## 2. Repo layout — what's tracked, what isn't, and why

```
MTE380 Project/
├── AT00001.md                          # SOURCE OF TRUTH — the lecture notes
├── version_a_linear.html               # THE ACTIVE FILE — see §3
├── HANDOFF.md                          # this file
├── docs/
│   ├── findings.md                     # Phase 0 verification results (read this too)
│   └── saturation-overshoot-fix.md     # earlier fix writeup (pre-"Task 1" era)
├── .gitignore
│
│  --- tracked in git, all five files above are `git ls-files` ---
│
│  --- NOT tracked (see .gitignore) ---
├── ball_on_incline_control.ipynb       # Python/NumPy reference notebook, user's local copy
├── Other Versions/                     # STALE — see warning below
│   ├── index.html                      #   dual-view A/B comparator (Version A vs B side by side)
│   ├── version_b_kinematic.html        #   standalone variable-pivot model
│   └── index - Copy.html               #   an old manual backup, safe to ignore
└── PDF Files/
    ├── ATT00001.pdf                    # PDF export of AT00001.md (same content)
    ├── ATT00002.pdf                    # ⚠ UNRELATED — different assignment, see below
    └── ATT00003.pdf                    # ⚠ UNRELATED — different assignment, see below
```

**⚠ `PDF Files/ATT00002.pdf` and `ATT00003.pdf` are not part of this
project.** They're about a completely different control-systems problem
("Flying Bird Through Walls" / a mass-spring-damper PID example, prepared
for a "Sanjeev Bedi"). They ended up in this folder by accident. They're
gitignored; leave them alone.

**⚠ `Other Versions/` is stale relative to `version_a_linear.html`.** These
three files predate — and were never updated with — any of the Task 1–5
work described in §4. They still use the old wall-clock-coupled physics
loop, have no trace buffer, no Textbook/Practical toggle, no predicted-vs-
measured analytics, and no model-mismatch banner. If a future task wants
that dual-view or variable-pivot functionality brought up to date, it's a
**port**, not something already done. Don't assume feature parity.

---

## 3. `version_a_linear.html` — the active file

Single self-contained HTML file (~1260 lines), no build step, no npm
dependencies. External deps are CDN-only: Tailwind CSS, Chart.js 4.4.4, and
`chartjs-plugin-annotation`. Open it directly in a browser — nothing to
compile.

### 3.1 High-level structure (grep for these section markers)

```
// ================= Physics =================              (~line 567)
// ================= Trace buffer (Task 2) =================  (~line 710)
// ================= Measured analytics (Task 4) =============(~line 784)
// ================= Canvas rendering =================        (~line 922)
// ================= Chart.js setup =================         (~line 1091)
// ================= Main loop =================              (~line 1200)
```

Plus, earlier in the file: constants (~line 267), the cubic solver /
pole↔gain conversion functions, the `state` object, UI event wiring
(sliders, tabs, geometry buttons, mode toggle), and the "Model & equations
reference" collapsible panel.

### 3.2 Key constants

| Constant | Value | Meaning |
|---|---|---|
| `g` | 9.81 | gravity |
| `K` | `(5/7)*g` ≈ 7.007 | plant gain used for **all** gain↔pole conversions — fixed regardless of geometry (see §4.5) |
| `L` | 1.0 | ramp length (m) |
| `thetaMaxDeg` / `thetaMaxRad` | 20° / 0.349 rad | actuator saturation limit |
| `GEOM` | `{solid: 5/7, hollow: 3/5, block: 1}` | rotational-inertia coefficient, `a = coeff*g*sinθ` |
| `DT_PLANT` | 0.001s | plant integration step (1 kHz), fixed |
| `DT_CTRL` | 0.005s | controller tick (200 Hz), fixed, zero-order hold in between |
| `MAX_FRAME` | 0.1s | clamp on wall-clock delta per rendered frame |
| `HIST_EVERY_N_CTRL_TICKS` | 4 | chart history sampled every 4th controller tick = 50 Hz |
| `xdRampTau`, `maxXdRate` | 0.5s, 0.5 m/s | setpoint-ramp refinement params (Practical mode) |
| `thetaSlewRate` | 3.0 rad/s | actuator slew-limit refinement param (Practical mode) |
| `TRACE_RATE_HZ` / `TRACE_CAPACITY` | 200 Hz / 12000 | trace buffer sample rate / capacity (60s) |
| `MIN_SAMPLES_FOR_METRICS` | 20 | Analytics panel won't compute measured values below this |
| Default gains | $K_p{=}8.67, K_i{=}18.26, K_d{=}1.94$ | hardcoded, **rounded** — not re-derived at runtime from $\zeta{=}0.7,\omega_n{=}4,p_1{=}8$ (close but not bit-identical; see `docs/findings.md` Finding 1) |

### 3.3 Architecture, in the order it was built (chronological — each is a git commit)

**Task 1 — Deterministic fixed-timestep loop** (`08ad4cb`, + correction `f383f76`).
Before this, the physics timestep was coupled to `requestAnimationFrame`
wall-clock delta, so trajectories depended on frame rate/CPU load/playback
speed. Now: plant integrates in fixed 1ms steps; every 5ms-worth of those, a
`updateController()` tick fires and its output is held (zero-order hold)
until the next tick. `frame(now)` only ever decides *how many* fixed steps
are owed this render frame (via an accumulator, speed-scaled) — never
changes step size. Chart history sampling was originally tied to render
frames too (same class of bug); now sampled at a fixed 50 Hz off the
controller-tick counter, independent of frame rate.

**Task 2 — Trace buffer + `window.dumpCSV()`** (`a5c8184`).
A **separate** high-rate (200 Hz) recording buffer, distinct from
`state.history` (which is chart-display-only: degrees, rolling 12s window,
plain arrays, 50 Hz). The trace buffer is preallocated typed arrays
(`Float64Array`/`Uint8Array`, capacity 12000 = 60s), radians-native, full
double precision. Resets on a "response start" — `resetSim()`, `setXd()`
(setpoint change), or a geometry change. **Stops recording (does not
overwrite) on overflow**, sets `traceOverflowed=true`, warns once via
`console.warn`. Console-only: call `dumpCSV()` in devtools to get a CSV
string with a `#`-prefixed metadata header (gains, geometry, active
refinements, marker info) followed by data rows. No UI, no download button
— deliberately out of scope for this task.

**Task 3 — Textbook / Practical mode toggle** (`6876312`, + fix `1b39d51`).
The controller has **four refinements** that are *not* in `AT00001.md`'s
literal eq. (17)–(18): derivative-on-measurement (vs. on-error),
setpoint ramp, anti-windup, actuator slew limit. These exist because a
literal implementation of eq. (18) saturates/kicks violently on any real
setpoint change (see `docs/findings.md` Finding 3). **Textbook mode** turns
all four off — literal eq. (18), including its warts, on purpose, so
students can see *why* the refinements exist. **Practical mode** (default)
has four independent checkboloxes, all on by default. Structurally, mode
is `state.refineCfg = {derivOnMeasurement, setpointRamp, antiWindup,
actuatorSlew}` (four booleans) — `updateController()`/`stepPlant()` read
this config; there is **no branch on a mode string** in the physics math,
by design (Textbook = all-false is structurally, not just behaviorally,
identical to Practical-with-everything-unchecked — verified in
`docs/findings.md`).

⚠ **Important, easy to get wrong:** `state.mode` (`'pid'`/`'pole'`, the
Mode‑1/Mode‑2 gain-tuning tab) and `state.controlMode`
(`'textbook'`/`'practical'`) are **two unrelated fields** with similarly-
named-adjacent purposes. Don't confuse them.

⚠ **The `e_prev` reset policy is subtle and was gotten wrong once already**
(see commit `1b39d51`). `setXd()` (a live setpoint change) must **NOT**
reset the derivative-on-error history (`state.ePrev` — actually, see below,
it doesn't exist as persisted state anymore). Resetting it there would
silently suppress the derivative kick that eq. (18) is *supposed* to
produce on a step — the kick is the lesson, not a bug. The correct reset
policy, as it stands: `resetSim()` — yes; `setXd()` — **no**; geometry
change — no-op either way; `controlMode`/checkbox flip — yes (via
`applyRefineCfg()`'s unconditional reset). Also worth knowing:
`state.ePrev` was deleted (it became dead/stale state once the trace
sampler was fixed to recompute `e` fresh rather than read a stored value) —
the derivative-on-error term now uses a **local** `e_prev`-equivalent
computed fresh each controller tick, refreshed unconditionally every tick
regardless of which derivative mode is active (a deliberate robustness
choice — confirmed and approved, see the Task 3 follow-up discussion in git
history if you need the full reasoning).

**Task 4 — Analytics panel: predicted vs. measured** (`7fd4e15`).
The panel already computed *predicted* %OS/t_r/t_s from the dominant pole
pair (in `refreshDerived()`, event-driven — recomputes on gain/mode
changes). This task added a **measured** column, computed by scanning the
trace buffer since the last marker, at a throttled 10 Hz (inside `frame()`,
timed against `now`, **not** a second `setInterval` clock). Direction-aware
(handles downward steps correctly), handles all edge cases explicitly (too
few samples, zero delta, trace overflow, "still ringing at end of trace" →
displays `"> N s"` as an explicit lower bound, never a false settled
number). Divergence >20% from predicted highlights that metric's tile
(reuses the existing amber warning styling). Pausing freezes the last
*computed* value (a cached `lastMeasured` object) rather than whatever an
interval happened to catch mid-update.

**Task 5 — Model mismatch banner** (`11d609b`).
`GEOM`'s coefficient changes the *actual* plant response, but `K` (used in
all gain↔pole formulas) stays fixed at $\frac{5}{7}g$ regardless — **this
mismatch is intentional**, not a bug, and it was invisible until this task.
A fourth banner (reusing the existing sky/blue informational styling
already established by `bounceNote`, deliberately *not* the amber/red
warning colors) shows whenever geometry ≠ solid sphere, states the design
K vs. the actual effective K with real numbers, and for the sliding block
adds a note that the rolling-without-slipping argument doesn't apply at
all. Static condition (computed once on geometry change and once at init —
not per-frame like the other banners). Banner stacking order, top to
bottom: `satBanner` (fault) → `unstableBanner` (fault) →
`bounceNote` (transient info) → `mismatchBanner` (persistent info) — faults
first, then transient events, then persistent info.

### 3.4 Quick-reference: important `state` fields

| Field | Meaning |
|---|---|
| `state.mode` | `'pid'` \| `'pole'` — Mode 1/2 gain-tuning tab (NOT the same as `controlMode`) |
| `state.controlMode` | `'practical'` \| `'textbook'` |
| `state.refineCfg` | `{derivOnMeasurement, setpointRamp, antiWindup, actuatorSlew}` — the four booleans |
| `state.geom` | `'solid'` \| `'hollow'` \| `'block'` |
| `state.xd` | user-set target (jumps instantly on `setXd()`) |
| `state.xdRamped` | what the controller actually tracks; smoothed toward `xd` if `setpointRamp` is on, otherwise pass-through-assigned to `xd` every controller tick (this pass-through, not a branch on `e`'s formula, is what makes Textbook mode structurally exact — see Task 3 notes) |
| `state.thetaCmd` | controller's saturation-clamped output, held (ZOH) between controller ticks |
| `state.thetaActual` | what's actually applied to the plant — slew-limited toward `thetaCmd` if `actuatorSlew` is on, otherwise `=thetaCmd` instantly |
| `state.commandSaturated` | controller-tick-rate: was the raw (unclamped) command beyond ±20°? |
| `state.angleAtLimit` | plant-tick-rate: is the *applied* angle currently pinned at the limit? |
| `state.saturated` | `commandSaturated \|\| angleAtLimit` — drives the saturation banner |
| `trace` / `traceIndex` / `traceMarker` | the Task 2 buffer, its write cursor, and its response-start snapshot (`{simTime, wallTimeMs, xd, x}`) |
| `lastPredicted` / `lastMeasured` | Task 4's cached predicted/measured metric objects, read by the Analytics render function |

---

## 4. Development environment constraints — read before "verifying" anything

**This Windows environment has no Node.js, no Python (the `python`/`python3`
on PATH are non-functional Windows-Store stub aliases), and no headless
browser.** Every piece of "verification" done during Phase 0 (Tasks 1–5)
was done one of two ways:

1. **Code-path / DOM inspection** — reading the actual shipped code and
   reasoning through it, for logic that's cheap to trace by hand (UI wiring,
   banner ordering, etc).
2. **A hand-ported JScript test harness**, run via Windows Script Host
   (`cscript script.js`), which is the only real script execution available
   here. This harness is a **second, independent reimplementation** of the
   physics/controller/trace-buffer logic in ES3-compatible JScript (no
   `Array.forEach`, no `Math.cbrt`, no arrow functions, no `let`/`const`
   destructuring — write plain ES3 `var`/`function` if you go this route).

**The harness approach is inherently risky and has already produced three
false results**, all documented in detail in `docs/findings.md` under
"Verification methodology" — worth reading in full before trusting any
harness-derived number:
1. Measured `thetaActual` (slew-limited, structurally can't show a
   discontinuity) where a test needed `thetaCmd`.
2. `newState(...)`-style test helpers that pre-seeded `xdRamped` already
   equal to the target, silently bypassing the setpoint-ramp refinement
   before a test run even started.
3. Logging once per simulated wall-clock frame instead of once per plant
   tick, which corrupted a speed-invariance check at higher playback
   speeds.

**No end-to-end browser test has ever been run on this project.** Every
claim about actual rendered behavior (chart appearance, banner layout,
button clicks) has been verified by reading code, not by seeing it render.
If you get access to a real browser or Node in your environment, that's
strictly better than continuing the JScript-harness approach — use it.

There is also no `git config user.name`/`user.email` set — commits show a
"configured automatically based on your username and hostname" warning each
time. Harmless, not fixed, not asked to be fixed.

---

## 5. What's NOT done yet / forward references

The task briefs occasionally referenced future phases that were **never
detailed to me** — only named in passing. Don't assume you know their scope;
ask the user.

- **"Task 6"** — mentioned in Task 2's brief: "[the trace buffer] exists so
  Task 6 can write golden traces." Implies a regression-testing task using
  `dumpCSV()`'s output as reference fixtures. Not specified further.
- **"Phase 2"** — mentioned in the `docs/findings.md` task brief: "these
  will become theory-page sections in Phase 2," and referenced as producing
  "Astro pages." Implies a separate static-site/theory-content phase
  consuming these findings. Not specified further.
- **"Phase 3"** — mentioned in the Task 3 e_prev-fix brief: "This matters
  for Phase 3 URL-encoded state, where geometry may be restored to a
  non-sphere value with no click ever occurring." Implies shareable-URL
  state encoding. Not specified further.

Also unresolved, from `docs/findings.md`'s own "Open questions" section:
no browser-based visual verification exists for any of Tasks 1–5; Chart.js
performance at 600 points/series is reasoned-not-measured; the %OS/t_r/t_s
*extraction* logic (peak detection, 10–90% crossing, 2% band) has no
independent-reference check, only the plant-simulation check in Finding 2.

---

## 6. Working conventions this project has followed

If you're continuing in an agentic/task-driven style similar to how Phase 0
was run, these patterns were established and the user relies on them:

- **Tasks are given with an explicit "Step 1: read and report, STOP" gate**
  before implementation. Respect it — summarize understanding with file/line
  references, wait for confirmation, *then* write code.
- **Verify with actual numbers, not assertions.** When a task asks to
  "confirm" or "report" a value, actually compute/run it — don't state an
  expected value as if it were observed. This project has caught multiple
  real bugs (in the harness, not just the app) precisely because
  measured-vs-expected mismatches were investigated rather than assumed
  away.
- **When something claimed doesn't add up, say so and dig in** — several
  corrections in the git history exist because a "that seems too clean"
  instinct was chased down (e.g. the Check 2 vs Check 4 exact-metric-match
  question, the Check 5 zero-delta implausibility question).
- **One commit per task**, generally with a commit message given (or
  closely specified) by the task brief itself. Push after committing.
  Confirm before committing when there's any ambiguity about scope; the
  user has explicitly authorized "handle commits for me" as a standing
  instruction in this project, but still reviews diffs before each commit
  in practice.
- **Do not touch `Other Versions/`, `PDF Files/`, or the notebook** unless a
  task explicitly calls for it — they're either stale, unrelated, or a
  local-only reference the user manages separately.

---

## 7. Fastest path to being useful

1. Read `AT00001.md` (the spec).
2. Skim `version_a_linear.html` top to bottom once — it's long but linear,
   organized in the sections listed in §3.1.
3. Read `docs/findings.md` in full — it's short (225 lines) and contains
   both the "why" behind several design decisions and the exact numeric
   verification results a future theory page will draw from.
4. `git log --oneline` and `git show <hash>` for any commit you need the
   full diff of — every task's actual code change is one commit, cleanly
   scoped.
