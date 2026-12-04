
# Extended Data

![**Extended Data Fig. 1 | The web console used for every experiment.** Headless-browser captures of the console at http://localhost:8765. **a**, Replay of the baseline figure-eight at t = 9 s: summary numbers (errors against the simulator's true state), the arm with tendon widths proportional to tension, the reference and payload paths, and synchronised plots of position and estimate error, payload angle and the six tensions. The left panel holds every robot, model, controller, sensing and simulator parameter; the right rail lists runs with their mean errors. **b**, Compare view of the four sensing modes on the figure-eight, with the parameters that differ from the first run. The Live tab (not shown) drives the same closed loop in real time from a keyboard or gamepad on the model plant.](figures/ed1_console.png){width=100%}

Table: **Extended Data Table 1 | Failure modes, how they are detected and avoided, and what this study shows.** Non-dimensional units (L, EI₀/L²) unless stated. The last column gives why each mode was not studied further here.

| Failure mode | Mechanism | Detection and prevention | Evidence in this study | Not addressed further because |
|---------------------|----------------------------|----------------------------------|-----------------------------|--------------------------|
| **Mechanics** | | | | |
| Payload drifts away | Under fixed tensions the payload sits on an unstable equilibrium (**K**~X~ not positive definite), mostly in front of the base | Feedback with m ω~n~² above the most negative stiffness; check **K**~X~ every step; live input accepted only where the payload could be held at rest | Unstable for 75–100% of fixed-angle tasks; open loop diverged at 8.7 s; loop margin 2.5 against −0.79 | A proof with **K**~X~ varying along the path and the estimator in the loop is open |
| Snap-through | λ~min~(**H**~II~) reaches zero at a fold and the arm jumps branch | Reject steps with a non-positive margin; check each segment every tenth step (the inverse map does not flag folds) | Margin above 2.8 in every task; folds mapped (Fig. 3c) | Recovery after a snap not designed |
| Branch jump in the controller | A nonlinear re-solve near a fold converges to another posture | Feedback as a linear correction only; posture switch only for a 5% gain with 0.3 s dwell | Earlier designs: a tension jumped to 12 and the arm snapped | Switch thresholds hand-tuned |
| Disk collision, chord collapse | The two holes of a pair coincide near a 173° segment bend; the tendon direction becomes singular | Bend limit in planning; more spacer disks per segment | Largest bend 140° | Disks modelled as thin, so their collision is not |
| Backbone yield or fatigue | Strain κh/2 exceeds the allowable | Strip thickness from the design curvature; curvature limit in planning | Largest κL = 4.1, always segment 2; sample design: strain 0.40% against 0.49% allowable | Allowables are handbook values, not test data |
| Twist of the arm | Out-of-plane loads (for example from a roll joint) or unequal strands twist the strips | Two strand rows at ±20 mm on a shared drum; stacked strips | Estimate: 2.6 N m rad^−1^ per tendon at a 60° bend, 0.01 for the strips | Planar model: no twist degree of freedom |
| Buckling | Co-contraction compresses the arm | Minimal co-contraction: compression only as bending needs | Straight arm buckles at 3–4 per pair under fixed totals | Out-of-plane and torsional buckling of the strips not analysed |
| **Tendons** | | | | |
| Tension lost to friction | Capstan loss e^−μφ^ over the wrap at the holes | Rolling elements or low-friction liners; friction-aware tension map; tension sensing at the anchor | Wraps of 99–142°: 16–22% at μ = 0.1, about 2% at μ = 0.01 | No plant models friction; needs hardware |
| Slack tendon or derailment | Tension below T~min~; a strand leaves its hole or catches a strip edge | Pretension T~min~ = 0.1; flared holes; detect by motor current or encoder | Never below T~min~ in the runs | Slack during violent pushes not studied |
| Stretch and creep | Length error read as pose error (about 5 L per L) | Size tendons for stiffness; low-creep fibre; recalibrate | Kevlar strands at 0.3 mm: stretch 0.017%, 0.6% of strength | Long-duration creep not tested |
| Unequal strand tensions | Friction or routing makes the two strands of a tendon differ | Symmetric routing; shared drum; watch out-of-plane deflection | Not modelled | Needs a spatial model |
| Wear, fretting, cold welding | Metal-on-metal sliding in vacuum | Dissimilar materials; ceramic or polymer eyelets; dry lubricant | Not modelled | Needs thermal-vacuum tests |
| **Control and estimation** | | | | |
| Estimate biased by model error | The encoder fix assumes the model's stiffness | Online stiffness calibration; an absolute fix (camera and fiducial) | Robot 10% stiffer: bias 44–51 × 10^−3^ L; PID cannot remove it | Calibration not implemented |
| IMU-only drift | A steady force mismatch reads as a position error | Use encoders; a better IMU | SOFA beams: 143 against 3.0 × 10^−3^ L; consumer IMU lost at 5.8 s | – |
| Rod vibration read as motion | Encoders-only estimation assumes disks at equilibrium | Keep the IMU in the loop; rod/payload mass ratio near 0.15 or below | On SOFA (rod mass 0.015), encoders only lost tracking | Rod dynamics not in the controller's model |
| Integral wind-up | The integrator charges during transients | Conditional integration triggered by push detection | 2 s after a push: 20% of peak with PID, under 3% with PD | Push detector not implemented |
| Correction saturation | A large disturbance exceeds the tension-correction cap | Cap with anti-windup; refuse commands near the limit | Above a push of 1.2 the peak error grows faster than linearly | Cap value hand-set |
| Missed deadline | Fallback steps take 20–35 ms; flight processors are slower | Fixed-iteration solvers, lower rate, precomputed segment tables, programmable logic | 1.1 ms mean, 2.4 ms 99th percentile on a desktop core | Not profiled on flight hardware |
| **Space environment and operations** | | | | |
| Thermal distortion | A sunlit face bends the strip with curvature αq/k | Low α/k material; coatings; multilayer insulation; recalibration | Carbon-fibre sample design: tip drift 0.26 × 10^−3^ L (0.05 mm) | Transients and disk–strip expansion mismatch not modelled |
| Outgassing, contamination | Polymer matrices and lubricants in vacuum | ASTM E595 screening (historically TML ≤ 1%, CVCM ≤ 0.1%); bake-out | – | Outside a simulation study |
| Radiation, atomic oxygen | Polymer degradation; upsets in electronics | Electronics in the shielded base; resistant coatings | – | Outside a simulation study |
| Actuator or tendon failure | A motor seizes or a tendon breaks; one pair is lost | Brake to a safe posture; redundancy with more segments; fault detection, isolation and recovery | – | Fault management not implemented |

{{TABLE_RUNS}}

# Supplementary Discussion

## 1. Design choices, the alternatives weighed, and why each was not taken further

Every choice below served one question first: can an exact model of the bowstring arm be inverted online and closed in a stable loop? Each alternative would merit a study of its own.

Table: **Supplementary Table 1 | Design choices.**

| Choice | Why | Alternatives and factors to weigh | How to take it further | Why not done here |
|--------------|------------------------|--------------------------|--------------------------|---------------------|
| Exact elastica segments, integrated by shooting | Bowstring segments are never arcs; folds and stability need exact mechanics | Constant curvature (fast, wrong here); a precomputed segment table (poor axial load near straight: up to 2% wrench error); a discretised rod (slower); learned surrogates | Tables or surrogates for flight processors, checked against shooting | Shooting met the real-time budget at 60 μs per evaluation |
| Base loads as unknowns | Well conditioned near straight segments, the usual state | Disk poses as unknowns stalled: 10^−4^ L of chord is tens of load units | – | – |
| Minimal co-contraction | Compresses the arm only as bending needs; holdable area 3.0 → 13.5 L² | Fixed totals (near buckling); co-contraction chosen for stiffness, possible with spare directions | Optimise co-contraction for **K**~X~ or stability margin | Three segments leave no spare direction |
| Online inverse at the reference, nothing precomputed | A new reference (live input) must be followed at once | Offline trajectory optimisation or continuation: smoother tensions, but only for known paths | Preview control over a short horizon | Kept fully online by design |
| Feedback as a linear correction | Cannot jump branch; damped near folds | All failed: solving the inverse map at the estimate (a tension jumped to 12, the arm snapped); re-solving at the reference with the feedback wrench (jumped posture near folds); cancelling **K**~X~ (unstable, as **K**~X~ changes with tension); a truncated pseudo-inverse (lost useful directions; condition number about 7 × 10^4^) | Gain scheduling on **K**~X~; model-predictive control with limits | The simple law met the goals |
| PID in wrench space | Removes steady model error on SOFA (7.2 → 3.0 × 10^−3^ L) | PD recovers faster after pushes; adaptive or robust laws | Conditional integration on push detection | Found late, in this study's sweeps |
| IMU and tendon encoders | Encoders give absolute shape, the IMU fast motion | IMU alone amplifies model error; encoders alone fail with rod vibration; vision; fibre-optic shape sensing | A camera fix from the servicer; stiffness calibration | Kept to sensors a flight arm would carry anyway |
| Implicit model plant and SOFA test plants | Real-time closed loop; independent mechanics | Physical prototype; a dynamic rod plant from the same equations | Rod dynamics by Till and colleagues' method | Simulation-only project |
| Planar arm | The minimal case with every mechanism | A roll joint at the base gives a solid-of-revolution workspace (Fig. 9b); a fully spatial arm needs two bending planes and torsion | Roll joint in the plant and controller; Cosserat rods per segment, tendons in 3D | Planar first, as on an air-bearing table |
| Three segments | The inverse map is square | More segments add spare directions (Fig. 10) | Reduced-gradient posture optimisation | A square inverse kept the controller simple |
| Non-dimensional units | Results hold for any size; one scale choice at the end | Physical units from the start would hide the scaling | – | – |
| Stacked strips; each tendon two strands in rows above and below | Chords cross the backbone's line without contact; out-of-plane moments cancel; the rows resist twist | One row through the gap (simpler, little twist resistance); a single strip with contact constraints | Spatial model with twist; detailed design of strips and disks | Planar model; mechanism level only |
| Massless arm | The arm follows the payload instantly; the plant is fast | Rod inertia matters above a rod/payload mass ratio near 0.15 | Rod dynamics in plant and estimator | Validated only by the SOFA plants |

## 2. Factors to weigh for a flight arm that the model leaves out

**Mechanical.** Disk thickness and hole shape, which change chord geometry and friction; tendon terminations; out-of-plane loads, torsion and the strips' lateral stability; contact with equipment, which a planar model does not see; launch loads and stowage.

**Actuation and sensing.** Motor and transmission friction and backlash, which corrupt commanded tensions; where tension is sensed (motor or anchor); compliance between encoder and tendon; the IMU's mounting, scale factor and bias drift, which the model's constant biases omit.

**Environment.** Thermal cycling over roughly −100 to +120 °C and gradients between sunlight and eclipse; outgassing, cold welding and lubricant loss in vacuum{{astm_e595,merstallinger2009}}; radiation, which favours keeping electronics in the base; atomic oxygen in low Earth orbit, which erodes polymers{{banks2004}}.

**Operations.** Ground testing under gravity, which needs air-bearing support for a planar arm{{rybus2016}}; calibration of stiffness and offsets before and during a mission; fault management for a lost tendon or motor; computation on space-grade processors{{lentaris2018}}.

## 3. A path to a flight-like demonstrator

1. Build the sample design (L = 0.2 m, carbon-fibre strips, Kevlar tendons) with rolling-element disks on a planar air-bearing table, with motor encoders, tension sensors at the anchors and a payload IMU.
2. Identify hole friction, segment stiffness and hole offsets, and compare the measured statics with the chain model, as was done here against SOFA.
3. Close the loop with this controller, with an external camera as ground truth, and add online stiffness calibration and a friction-aware tension map.
4. Test in thermal vacuum for outgassing, thermal drift, tendon wear and cold welding over many cycles.
5. Inject faults (a slack tendon, a stuck motor, a dropped IMU) and develop fault detection, isolation and recovery.
6. Extend to four or more segments, add the roll joint of Fig. 9 for spatial motion, and test catching drifting objects.
