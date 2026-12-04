---
title: "Online control of a slender bowstring arm from exact rod mechanics, for work in confined spaces in orbit"
lang: en-GB
---

::: {custom-style="Author"}
Goraksh Bendale^1^
:::

::: {custom-style="Affiliation"}
^1^Indian Institute of Science, Bengaluru, India.
:::

::: {custom-style="Affiliation"}
Draft for review, 25 November 2026. Correspondence and requests for materials should be addressed to G.B.
:::

::: {custom-style="Abstract"}
Robots servicing spacecraft must often reach through small openings, where a jointed arm needs a motor at every joint. A tendon-driven continuum arm keeps all motors and electronics in a shielded base. In its simplest form the tendons run as straight strings between spacer disks, so the pull depends on the arm's own shape. Here we model such a bowstring arm exactly, as a chain of elastic segments each described by three numbers, and invert the model at every 10 ms control step. Under tension control alone the payload is unstable for 75–100% of every fixed-angle task. A linear feedback correction, fed by a tip inertial sensor and tendon-length encoders, tracks seven tasks with mean errors of 0.4–2.7 × 10^−3^ segment lengths, and 3.0 × 10^−3^ on an independent finite-element simulator. Across 87 simulations, the largest errors came from the state estimate, which inherits any error in the modelled stiffness, and from the integral term, which slows recovery after a push. For a 0.6 m arm with carbon-fibre strips and Kevlar tendons, this means mean tracking errors below 0.6 mm for a 163 g payload, with tensions below 3 N; hole friction is the main hardware risk.
:::

Robots in orbit now dock with, refuel and repair spacecraft that were never designed to be serviced^1–4^. Much of this work happens in crowded volumes, behind panels and between tanks, reached through ports a few centimetres wide (Fig. 1a). A rigid-link arm gets there only with many joints, each with a motor, gearbox and cabling that must survive vacuum, radiation and thermal cycling. Continuum arms bend along their whole length instead^5–9^. Driven by tendons pulled from the base, they keep every actuator and circuit in one shielded box, and the arm itself is a passive spring. Such arms have been built for inspection in tight spaces, in space^10^ and in aero-engines^11^.

The simplest tendon-driven arm threads each tendon through holes in a few spacer disks on an elastic backbone, so that between disks the tendon runs straight, like a bowstring. A continuously guided tendon pair applies a pure couple set by the difference of its two tensions^12^. A straight chord instead pulls along a line that turns as the arm bends (Fig. 2b). The pull then depends on the shape, both tensions of a pair matter, and the segments are not circular arcs, so the constant-curvature model^7^ does not apply. Such arms have been studied with point-contact and discrete-load models^13–16^ and with full Cosserat-rod models^17,18^. Model-based control of continuum and soft arms has relied on constant-curvature or low-order models^19–22^, and Cosserat dynamics were only recently made fast enough for real time^23^. What has been missing is a model of the bowstring arm exact enough to trust near folds and instability, yet cheap enough to invert online.

Here we give such a model and build an online controller on it. Each segment, loaded only at its ends, is an elastica^24,25^ described by three base-load numbers. Taking these loads rather than the disk poses as unknowns keeps the equations well conditioned for nearly straight segments. The arm's energy gives two stability tests, one for the arm's shape and one for the payload under fixed tensions, and solving the model for the tensions gives the controller's feedforward. The tests show that tension control alone leaves the payload unstable over most of the useful workspace. We supply the missing feedback as a damped linear correction of the feedforward tensions, which cannot jump between equilibrium branches. We test the controller in simulation on three plants, the simulated robots it drives: one built from the same model and two independent finite-element models. Finally, we trace each remaining error to its cause and give the arm's performance in physical units for a sample design with carbon-fibre strips and Kevlar tendons.

All quantities are non-dimensional except time, which stays in seconds (Table 1).

# Results

## The bowstring arm

The arm is a thin backbone clamped at a base and divided into three segments of length *L* (Fig. 1b). Rigid disks sit at the base (disk 0) and at the end of each segment (disks 1–3). Tendon pair k runs from two motors behind the base through holes at offsets ±*d*~k~ in disks 0 to k − 1 and is anchored at disk k, with d = (0.15, 0.20, 0.25) L. Pair 1 therefore bends segment 1 only, while pair 3 pulls on every disk. A rigid payload (*m* = 0.1, *I* = 0.009) is fixed to disk 3, and its pose **X** = (*x*, *y*, *ψ*) must follow a reference **X**\*(t).

In use (Fig. 1a), a servicing spacecraft carries the six tendon motors and the electronics, and the arm carries only a small inertial measurement unit (IMU) in the payload. In orbit the payload has mass but no weight, so the planar, gravity-free model (assumption A1, Methods) holds naturally. On the ground the arm would be tested on a planar air-bearing table, as space manipulators usually are^26^.

![**Fig. 1 | The bowstring arm and its use.** **a**, A servicer reaches through an access port into a crowded spacecraft bay. The six tendon motors, the electronics and their shielding stay in the servicer; the arm is passive. Arm shape computed by the chain model (tension differences D = (0, 0, 2.1) EI₀/L²). **b**, Anatomy, computed at D = (1.0, −1.5, 2.0): three segments of length *L*, disks 0–3 and three tendon pairs (colours kept in every figure), each anchored at its own disk; each tendon is two strands, one above the other (Fig. 2a). Pulling pairs in opposite senses gives an S-shape. Payload pose **X** = (*x*, *y*, *ψ*). Section A–A is drawn in Fig. 2a.](figures/fig1_arm.png){width=100%}

The backbone is two flat strips stacked out of the plane of motion with a gap between them (Fig. 2a). Each tendon is split into two strands, wound on the same motor drum and running in two rows, one above and one below the strip stack. A chord can therefore cross the backbone's line without touching it, so the crossing chords in the model are physical, not a shortcut. In the plane the two strands act exactly as the single tendon of the model. Out of the plane their moments cancel, and the rows resist twisting by structure (estimated in the sample design below), which together with the stack's out-of-plane stiffness keeps the motion planar. The one remaining singularity is two holes of a pair coinciding, at a segment bend near 173°, where the disks would collide.

![**Fig. 2 | How a bowstring tendon loads the arm.** **a**, Section A–A of Fig. 1b (not to scale): two strips of thickness *h* and width *b*, stacked out of plane with a gap *g*. Each tendon is two strands in rows at ±*z*~r~, above and below the strips and symmetric about the plane of motion, so a chord crossing the backbone's line does not touch it. In-plane bending stiffness *B* = 2*E bh*³/12. **b**, A continuously guided tendon applies a pure couple *M* = *d*(*T*⁺ − *T*⁻) to its section. A bowstring chord pulls its two holes together along a unit vector **u** that turns with the bend, so the force depends on the shape and both tensions of a pair act. **c**, Free body of an intermediate disk j: the end wrench **g**~i~ of the segment below, the base load **L**~i+1~ of the segment above, two chords of each tendon passing the disk and one chord of the tendon anchored there. Equilibrium is **G**~j~ = 0, with **J**~ij~ = ∂**r**~i~/∂**P**~j~ (Methods).](figures/fig2_mechanism.png){width=100%}

## Exact mechanics from three numbers per segment

Because the tendons touch the backbone only at the disks and the arm's inertia is neglected (Methods), no load acts inside a segment. Its internal force is constant, and its shape obeys the planar elastica,

$$x' = \cos\theta,\quad y' = \sin\theta,\quad \theta' = \frac{M}{B_i},\quad M' = n_x\sin\theta - n_y\cos\theta, \qquad (1)$$

from a clamped start in the frame of the disk below. The three numbers **L**~i~ = (*n*~x~, *n*~y~, *M*~0~) fix the whole segment. Integrating equation (1) gives its end pose **r**~i~, its bending energy *V*~i~ and, by Castigliano's theorem, its end wrench **g**~i~ = ∂*V*~i~/∂**r**~i~ = (*n*~x~, *n*~y~, M(1)). The disk poses follow by composition, **P**~i~ = **P**~i−1~ ⊕ **r**~i~(**L**~i~). The tendons add the potential Σ *T*~k~^±^ *λ*~k~^±^, where λ is a tendon's length as a sum of straight chords, and each intermediate disk must be in equilibrium (Fig. 2c). With the nine base loads as unknowns, the equilibria of disks 1 and 2 (six equations) and the payload pose (three) close the system.

We use the loads, not the disk poses, as unknowns because a nearly straight segment is extremely stiff along its chord: a chord change of 10^−4^ L corresponds to tens of load units. Equations in the poses are therefore badly conditioned in the shallow arcs where the arm spends most of its time. The variational equations of (1) are integrated alongside it, so one pass gives every derivative, and one evaluation of the whole chain takes about 60 μs in compiled code. Against an independent discretised rod (160 elements per segment), rest disk poses agree to 2.5 × 10^−4^ and payload wrenches to 5 × 10^−5^.

The same chain gives what the stability analysis and the controller need (Fig. 3a). With the payload held at **X** under tensions **T**, it gives the wrench **w** the arm applies and the payload stiffness **K**~X~ = **H**~XX~ − **H**~XI~**H**~II~^−1^**H**~IX~, a Schur complement of the energy Hessian **H**. Solved instead for the tensions that produce a wanted wrench at a pose (the inverse map), it gives the controller's feedforward. Each tendon pair is set by one tension difference *D*~k~, with the slack side held at *T*~min~ = 0.1 ("minimal co-contraction"), so for three segments the inverse map is a square system of 12 equations in 12 unknowns. Two stability tests follow. The arm's shape is stable when every segment is stable with both ends held and *λ*~min~(**H**~II~) > 0, by an inertia-additivity argument^27^. A payload left alone under fixed tensions is stable only if **K**~X~ is positive definite.

![**Fig. 3 | The model, and why feedback is needed.** **a**, The model as computed, with the equation in each box. The chain gives the payload wrench and stiffness, the tensions for a wanted wrench (the inverse map, used as the feedforward) and the stability tests. **b**, Where the payload can be held. Each 0.1 L cell reached by the tension scan (64,000 tension sets, 44,945 with a stable arm) is blue if some configuration there holds the payload without feedback (**K**~X~ positive definite) and red if every one is open-loop unstable. Dashed, the test circle; solid, the figure-eight. **c**, Bistability and snap-through: payload position held at (2.9, 0) L and its angle swept, with fixed pair totals and D = 0. Black, stable; red dashed, unstable; grey, the mirrored branch. At the fold (dot) the arm snaps to the other branch. **d**, Position error on a circle of radius 0.55 L (16 s lap) against the plant's true state. Grey, feedforward only, diverging at 8.7 s; violet, with feedback from a tip IMU alone. Shaded, where **K**~X~ is not positive definite. Panel **d** comes from the project's earlier closed-loop scripts, not the console.](figures/fig3_model.png){width=100%}

## Tension alone cannot hold the payload where tasks need it

The payload test fails often. Of 64,000 tension sets scanned (|*D*~k~| ≤ 8), 44,945 give a stable arm, and in 13% of these the payload sits on an unstable equilibrium. These cases fill the region in front of the base, at *x* between about 1 and 2.5 L, where most manipulation would happen (Fig. 3b). Over 3.9 L² of the workspace, every configuration that reaches a point is open-loop unstable. Along the tasks of Fig. 5 the smallest eigenvalue of **K**~X~ is negative for 75–100% of the time with a fixed payload angle, and for 29% of a circle with the angle free (Fig. 8b). The resulting drift is slow, with time constants √(*m*/|*k*|) of 0.3–1 s, but relentless: with feedforward alone the payload left a circle and diverged after 8.7 s (Fig. 3d). The inverse map gives no warning, because it stays smooth across a fold; the sign of det(∂**D**/∂**w**) flips instead, and matched the sign of the stability margin at all 7,353 points checked. A controller must therefore test stability explicitly.

The arm's shape can also lose stability. With the payload position held and its angle swept, the arm can bow up or down, and between two folds both shapes exist (Fig. 3c). At a fold *λ*~min~(**H**~II~) crosses zero and the arm snaps to the other branch.

How the tensions are parametrised matters as much as the controller. A first version held each pair's total tension fixed, which compressed the arm by 7.5 EI₀/L² at all times, close to the straight arm's buckling load under co-contraction (3–4 per pair), and the payload could be held over only 3.0 L². With minimal co-contraction the arm is compressed only as much as bending needs, and the area grows to 13.5 L² for the least-tension posture reached continuously, and to about 15 L² over all postures (13.2 L² even with tensions capped at 8). The workspace is a C around the base rather than a ring, because each lap around the base adds 2π to the arm's total turning.

## Online feedforward with a linear feedback correction

At every 10 ms step the controller solves the inverse map at the reference pose **X**\*, asking for the wrench **w**~ff~ = **M**$\ddot{\mathbf{X}}$\* that the payload's acceleration needs (Fig. 4), with **M** = diag(m, m, I). Warm-started from the last two steps, the solve takes 2–4 Newton iterations. A step is accepted only if every tension is at least *T*~min~ and the arm is stable (see Failure modes and their margins). Otherwise the reference generator offers alternatives in the same step (brake, coast or hold). Nothing is precomputed for a particular trajectory, so the same controller follows a lap, a written word or a gamepad.

Four simpler feedback designs failed, either by jumping to another posture near a fold or by destabilising the loop (Supplementary Table 1). What works is to treat the feedback wrench,

$$\mathbf{w}_{\mathrm{fb}} = \mathbf{M}\left(\mathbf{K}_d\dot{\mathbf{e}} + \mathbf{K}_p\mathbf{e} + \mathbf{K}_i\textstyle\int \mathbf{e}\,dt\right),\qquad \mathbf{e} = \mathbf{X}^{*} - \hat{\mathbf{X}}, \qquad (2)$$

as a small change of the feedforward solution. The change comes from the inverse map's Jacobian **J** by a Tikhonov-damped solve^28,29^, with each tension-difference change capped. No nonlinear problem is solved inside the loop, so the posture cannot change branch. Linearised about the reference, the proportional–derivative part gives

$$\mathbf{M}\ddot{\mathbf{e}} + \mathbf{M}\mathbf{K}_d\dot{\mathbf{e}} + (\mathbf{M}\mathbf{K}_p + \mathbf{K}_X)\,\mathbf{e} = 0, \qquad (3)$$

which is stable while **M K**~p~ + **K**~X~ is positive definite. The arm's own stiffness adds to the feedback spring, so the loop is stable where the open-loop payload is not, as long as the feedback outweighs the most negative stiffness: *m* *ω*~n~² = 2.5 against −0.79, the most negative value met in the tasks (Fig. 8a). The gains are *ω*~n~ = 5 rad s^−1^ in x and y and 15 rad s^−1^ in ψ, critically damped, with an integral corner at 0.2 *ω*~n~ and anti-windup^30^.

The state comes from a navigation-grade IMU in the payload, integrated by strapdown^31^, and from the six tendon lengths read by the motor encoders. The encoders fix the pose through the model, as the pose whose model tendon lengths match the measured ones. A complementary filter^32^ with a 3 rad s^−1^ crossover blends this fix into the IMU estimate. Tensions are commanded; lengths are only measured.

The plant is the simulated robot the controller drives. The model plant moves the payload under the wrench from the chain model, with the arm quasi-static. It is stepped implicitly by the BDF-α scheme of Till and colleagues^23^, so each 1 ms step is one boundary-value problem solved by shooting on the base loads. It agrees with explicit fourth-order Runge–Kutta (RK4) at 0.25 ms to 1.4 × 10^−4^ over a 2 s open-loop divergence. With eight simulations sharing the processor, it runs the closed loop 2.3 times faster than real time. Two independent plants, both with rod mass, test the controller on mechanics it was not built from: SOFA^33^ corotational beams with SoftRobots cables^34^, and SOFA Cosserat constant-strain sections^35,36^.

![**Fig. 4 | The closed loop, with the equation each block computes.** Control runs every 10 ms, plant and sensors every 1 ms. *σ*~i~, **u**~i~, **v**~i~ are the singular values and vectors of the inverse map's Jacobian **J**; **b** holds −**w**~fb~ in the wrench rows; μ = 10^−6^ *σ*~max~; ε = 0.05 smooths the tension map at *D*~k~ = 0; **J**~λ~ is the derivative of the tendon lengths with the inner disks following the payload. Violet box: linearised error dynamics and stability condition, with the default numbers.](figures/fig4_control.png){width=100%}

## Tracking across tasks

Every experiment was run through the project's web console, which stores, replays and compares simulations with their full configuration (Extended Data Fig. 1). With the baseline set-up (model plant, IMU and encoders, proportional–integral–derivative (PID) feedback), the payload completed all seven tasks without a refused step (Fig. 5). Mean position errors were 0.44 × 10^−3^ L when turning in place (wrist), 0.81–1.48 × 10^−3^ L on the line, writing, figure-eight and rounded-rectangle tasks at a fixed payload angle, and 2.05 × 10^−3^ L on a circle with the angle free. Angle errors stayed below 0.35°. In the writing task the tip writes "ME246" for 47.8 s while the payload aims at a fixed point to within 0.21°. Three unannounced pushes while holding raised the maximum error to 14 × 10^−3^ L.

On the figure-eight, pairs 1 and 2 trade tension between their sides as the payload crosses the loops, while pair 3 stays near its pretension for most of the lap (Fig. 5e). The largest tension was 8.2 at a fixed angle and 4.9 with the angle free, where the controller picks the least-tension angle. A controller step took 1.1 ms on average (2.4 ms at the 99th percentile) at a fixed angle and 2.3 ms (4.2 ms) with the angle free, well inside the 10 ms budget.

![**Fig. 5 | Tasks run through the web console on the model plant.** Baseline set-up: implicit model plant, navigation-grade tip IMU and tendon encoders, PID feedback. **a–d**, Arm at the end of each task (dark) and at four earlier instants (light), the reference path (grey dashed) and the payload's true path (violet). **a**, Figure-eight at fixed angle, 16 s. **b**, Rounded rectangle at fixed angle ("waiter"), 16 s. **c**, Wrist: position held while the payload turns from 20° to 135° and back, 15 s. **d**, Writing "ME246" and underlining it, payload aimed at a fixed point, 47.8 s. **e**, Figure-eight: the six tensions (solid T⁺, dashed T⁻) and the position error. **f**, Mean (dot) and maximum (bar end) position error for the seven tasks, from the true pose to the reference at the same instant. One run per task.](figures/fig5_tasks.png){width=100%}

## Which parts of the set-up matter

We varied one element of the set-up at a time on the figure-eight (Fig. 6). Sensing matters most when the model is imperfect. On the model plant, encoders alone (1.75 × 10^−3^ L) or the IMU alone (2.63 × 10^−3^ L) were almost as good as perfect state (1.24 × 10^−3^ L). On SOFA beams the IMU alone gave 143 × 10^−3^ L, against 3.0 × 10^−3^ L with encoders added and 2.2 × 10^−3^ L with perfect state. The IMU-only estimator compares measured with predicted acceleration, so it reads SOFA's small residual force mismatch (about 0.006 EI₀/L²) as a position error, amplified by the soft payload stiffness; the encoders measure the shape directly and avoid this. A tactical-grade IMU worked with encoders (1.85 × 10^−3^ L) but drifted to 30 × 10^−3^ L alone, and a consumer-grade MEMS IMU alone lost the payload after 5.8 s.

Without the acceleration term in the feedforward (**w**~ff~ = 0) the error rose fivefold, to 6.4 × 10^−3^ L. On SOFA beams the integral term halved the error (7.2 to 3.0 × 10^−3^ L), because the plant's discretisation acts like a steady force error. On the model plant it made no difference.

The most instructive case is a robot 10% stiffer than the model in every segment (Fig. 6c,d). With perfect state, the integral term cut the mean error from 61 to 15 × 10^−3^ L. With IMU and encoders it did not: PID gave 42 × 10^−3^ L against 37 × 10^−3^ L for proportional–derivative (PD) feedback. The integral term did drive the estimate to the reference, cutting the control error from 76 to 18 × 10^−3^ L. But the estimate itself was off by 44–51 × 10^−3^ L, because the encoder fix assumes the model's stiffness. The binding constraint is the estimator's dependence on the model, not the control law. Sweeping the first segment's stiffness from 0.7 to 1.3 times the model value gives a V-shaped error, about 3–4 × 10^−3^ L at ±5% and 15–26 × 10^−3^ L at ±30%, nearly the same for PD and PID (Fig. 6e). With a payload three times heavier than modelled, PD did better than PID (11.7 against 14.8 × 10^−3^ L; Fig. 6f).

![**Fig. 6 | One task, many model–controller set-ups.** Figure-eight, 16 s; mean (dot) and maximum (bar end) position error against the plant's true state, log scale; violet, the baseline. **a**, Sensing and IMU grade on the model plant; the consumer-grade IMU alone lost the payload at 5.8 s. **b**, Plants: SOFA beams with 160 corotational elements per segment, SOFA Cosserat with 20 constant-strain sections per segment, both with rod mass (0.015 EI₀ s² L^−3^ in total). **c**, Controller variants, with the model matching the robot and with the robot 10% stiffer in every segment. "Static feedforward" sets **w**~ff~ = 0. **d**, Stiffer robot: mean error split into the control error $|\hat{\mathbf{X}} - \mathbf{X}^{*}|$ (grey) and the estimate bias $|\mathbf{X} - \hat{\mathbf{X}}|$ (violet). **e**, Mean error against the robot's first-segment stiffness relative to the model; PID (violet), PD (grey). **f**, The same against the robot's payload mass relative to the model's. One run per set-up; IMU noise and bias fixed by seed.](figures/fig6_setups.png){width=100%}

## Speed, pushes and computation

Error grows about linearly with speed (Fig. 7a). On the free-angle circle the mean error rose from 1.4 × 10^−3^ L at a peak speed of 0.27 L s^−1^ to 5.2 × 10^−3^ L at 1.30 L s^−1^. Unannounced pushes of 0.05 s gave peak errors proportional to their size up to a push of 1.2 EI₀/L², about 0.036 L per unit of push (Fig. 7c). Beyond that the tension correction reached its cap, the largest tension stopped at 8.4, and the peak grew faster, to 0.107 L for a push of 2.0. Here the integral term had a cost (Fig. 7b,c). Two seconds after a push, PID still carried 20% of the peak error and PD under 3%, because the integrator charged during the transient and then unwound at its 1 rad s^−1^ corner. Conditional integration triggered by push detection would avoid this trade-off.

Feedback bandwidth has an optimum (Fig. 7d). With the 10% stiffer robot and PD feedback, the payload was lost at *ω*~n~ = 2 rad s^−1^. Above that the error fell roughly as 1/*ω*~n~², as the static error of equation (3) predicts, from 135 × 10^−3^ L at 3 rad s^−1^ to 13 × 10^−3^ L at 8 rad s^−1^. It rose again at 10 rad s^−1^, probably limited by the 100 Hz control rate and the 3 rad s^−1^ estimator crossover; we did not isolate the cause.

The controller fits its real-time budget on a desktop processor (Fig. 7e), and the model plant runs faster than real time (Fig. 7f). The SOFA plants do not (beams 0.31 and Cosserat 0.14 times real time), so the console's live gamepad mode uses the model plant only.

![**Fig. 7 | Speed, pushes, bandwidth and computation.** Model plant unless stated. **a**, Circle of radius 0.55 L, angle free: mean and maximum error against the peak speed of one lap (laps of 24 to 5 s). **b**, Holding a pose under three 0.05 s pushes of 0.8 EI₀/L² (+x at 2 s, −y at 4 s, a twist one-eighth the size at 6 s), PID (violet) and PD (grey). **c**, Peak error after the first push (grey band; the same for PID and PD) and the error remaining 2 s later, against push size. **d**, Mean error against the x, y feedback bandwidth; PD feedback, robot 10% stiffer than the model; the run at 2 rad s^−1^ lost the payload at 11.8 s. **e**, Controller time per 10 ms step (feedforward, feedback and estimator correction) on one core of an Intel Core i7-12700, figure-eight (fixed angle) and circle (free angle). **f**, Simulated time over wall time for the figure-eight on each plant, eight runs sharing the processor.](figures/fig7_limits.png){width=100%}

## Failure modes and their margins

We recomputed the model's margins at every stored frame of the task runs (Fig. 8). Extended Data Table 1 lists every failure mode we know of, with how each is detected and avoided. Four stand out.

**Open-loop instability.** The payload is open-loop unstable for 75–100% of every fixed-angle task (Fig. 8a,b), a property of tension-driven bowstring arms rather than of the controller. The feedback outweighs the most negative stiffness by a factor of three.

**Snap-through.** The arm's margin *λ*~min~(**H**~II~) stayed above 2.8 in every task, far from a fold (Fig. 8a). The inverse map returns tensions for a requested pose even when the arm would be unstable there, so it cannot warn that a fold is near. The controller therefore rejects any step whose margin is not positive. Every tenth step, and every step once the margin is small, it also checks that each segment, held at both ends, is stable on its own.

**Backbone strain.** The largest curvature in any task was κL = 4.1, always in segment 2 (Fig. 8c). The largest segment bend was 140°, against the 173° at which two holes of a pair coincide (Fig. 8d). The curvature sets the strain *ε* = *κh*/2 that the strips must take, and through it the strip thickness of the sample design below.

**Friction at the holes.** The model assumes frictionless holes, but a bowstring tendon turns at every hole it passes, and the most-wrapped tendon turned through 99–142° in total. By the capstan relation, with a friction coefficient of 0.1 it would lose 16–22% of its tension between motor and anchor (Fig. 8e). That is more than any model error tested here, and probably the dominant error on hardware^13,37^. Rolling elements or low-friction liners at the holes (μ ≈ 0.01 gives about 2%) and a friction-aware tension map are the remedies.

![**Fig. 8 | Margins against the failure modes along the console tasks.** Recomputed with the chain model at the 25 stored frames per second of each baseline task run. **a**, Figure-eight: the smallest eigenvalue of the payload stiffness **K**~X~ (top; shaded where negative, so the payload would drift without feedback; dashed, the feedback's −*m* *ω*~n~², below which the loop of equation (3) would be unstable) and the arm's stability margin *λ*~min~(**H**~II~) (bottom). **b**, Share of each task during which the payload is open-loop unstable. **c**, Largest curvature in each segment; the sample design (Table 2) uses 1.25 times the largest value, 4.1. **d**, Largest bend of any segment, against the bend at which two holes of a pair coincide. **e**, Tension lost to friction at the holes by the capstan relation, 1 − e^−μφ^, against a tendon's total wrap angle φ, for four friction coefficients μ; shaded, the range of the largest wraps in the tasks (99–142°).](figures/fig8_margins.png){width=100%}

## Performance of a sample design

Everything above holds for any arm of this geometry once a length and a stiffness are chosen. As an example we take segments of *L* = 0.2 m (a 0.6 m arm), a backbone of two unidirectional carbon-fibre strips 10 mm wide with a 4 mm gap, and tendons of two Kevlar 49 strands, 0.3 mm in diameter, in rows 20 mm above and below the strips (Table 2). The strip thickness, 0.39 mm, follows from the strain limit at 1.25 times the largest curvature in the tasks (Methods). Carbon fibre gives a stiff, light strip that barely expands along its fibres. Kevlar is strong and light, and at this size it is loaded far below its strength.

The force unit is then EI₀/L² = 0.325 N, and with a 163 g payload every simulated time history holds in seconds. The arm weighs 7.2 g, 4% of the payload, well below the rod-to-payload mass ratio of 0.15 at which the SOFA plants still tracked. The seven tasks track to 0.09–0.54 mm on the model plant and the figure-eight to 0.60 mm on SOFA beams, with tendon tensions up to 2.7 N; at the fastest lap tested, 0.26 m s^−1^ peak, the mean error is 1.0 mm. A robot 10% stiffer than its model would err by 7.3–8.5 mm, so stiffness calibration is the first task for hardware. The backbone strain peaks at 0.40% against an allowable 0.49%, each strand carries 0.6% of its strength and stretches by 0.017%, and sunlight on one face moves the tip by 0.05 mm.

The forces are small: the largest push the loop rejects linearly is 0.39 N for 0.05 s. That suits orbit, where a 163 g camera or probe has no weight, but on the ground the arm would need air-bearing support^26^. The binding constraint is the curvature the tasks demand. At a fixed strip width the force unit varies as the inverse cube of the design curvature, so giving up the tightest curls (*κ*~d~L from 5.1 to 2.5) would raise it about 8.5-fold. For this design the main risks are friction and abrasion of the Kevlar at the disk holes (Fig. 8e), ultraviolet light and atomic oxygen, which degrade the aramid^38^, and brittleness and matrix outgassing of the composite^39^.

Fig. 9 shows how the sample design would be built and used. A twist of a bent segment lengthens one strand of a tendon and shortens the other, and the shared drum cannot take up the difference, so the strands resist the twist: about 2.6 N m rad^−1^ per tendon at a 60° bend, against 0.01 N m rad^−1^ for the strips alone (Methods). A roll joint at the base turns the plane of motion about the base axis *x*. The planar workspace then sweeps a solid of revolution, and the catcher's position is set in cylindrical coordinates (*x*, *ρ*, *φ*): the planar controller sets *x* and *ρ*, and the roll joint sets *φ* (Fig. 9b). Such an arm could catch an object drifting towards the servicer. In orbit the object moves in a straight line at constant velocity, so the catcher can be brought onto its path, matched to its velocity and then braked. Neither the roll joint nor catching was simulated, and the out-of-plane loads of the roll motion are not modelled. As estimates, catching an object as heavy as the catcher doubles the moving mass, and the loop tolerated three times the modelled mass in the mass sweep (2.3–3.0 mm at this scale; Fig. 6f). Braking the pair from 0.26 m s^−1^ with one force unit (0.33 N) would take about 0.26 s over 34 mm.

![**Fig. 9 | The sample design in three dimensions.** An illustration; arm shapes from the chain model, dimensions of Table 2. **a**, Construction from the base to just past disk 1, seen almost along the plane of motion (*z* is out of the plane): two carbon-fibre strips (10 mm × 0.39 mm) stacked with a 4 mm gap, spacer disks with two rows of six holes, and each tendon split into two strands, so that six strands run 20 mm above the strips and six 20 mm below. Pair 1 ends at disk 1 (filled holes). Both strands of a tendon wind on one motor drum in the servicer. A roll bearing at the base turns the arm about the *x* axis. **b**, Catching in cylindrical coordinates. The roll joint sets the angle *φ* of the plane of motion; in that plane the controller places the catcher at axial position *x* and radius *ρ*. The plane carries the map of Fig. 3b at this scale. An object drifting towards the servicer moves in a straight line (dashed); the catcher meets it on its path, matches its velocity and brakes it (violet). The roll joint and catching were not simulated.](figures/fig9_3d.png){width=100%}

Table: **Table 2 | The robot's performance for a sample design: carbon-fibre strips and Kevlar tendons, L = 0.2 m.** The strip thickness is set by the strain limit (fatigue strength at about 10^7^ cycles divided by 1.5) at a design curvature 1.25 times the largest in the tasks (*κ*~d~L = 5.1). With the payload mass below, every simulated time history holds in seconds; a heavier payload slows all motions by the square root of the mass ratio. Errors are from the console runs (baseline set-up unless stated) against the plant's true pose. Representative handbook properties, not qualified allowables.

| Quantity | Non-dimensional | Sample design |
|----------------------------------------|----------------------|----------------------------------|
| **Design** | | |
| Arm length | 3 L | 0.6 m |
| Hole offsets *d*~k~ | 0.15, 0.20, 0.25 L | 30, 40, 50 mm |
| Backbone | Two strips, *B*~i~ = 1 | Unidirectional CFRP, two strips 10 mm × 0.39 mm |
| Bending stiffness EI₀ | 1 | 13.0 × 10^−3^ N m² |
| Tendons | Inextensible, one per side | Kevlar 49, 0.3 mm; two strands per tendon, in rows at ±20 mm, on one drum |
| **Scales** | | |
| Force unit EI₀/L² | 1 | 0.325 N |
| Payload mass *m* (dynamics in seconds as simulated) | 0.1 | 163 g |
| Payload rotational inertia *I* | 0.009 | 5.9 × 10^−4^ kg m² |
| Arm mass | Neglected | 7.2 g (0.04 of the payload) |
| **Performance from the console runs** | | |
| Area where the payload can be held | 13.5 L² | 0.54 m² |
| of which open-loop unstable everywhere | 3.9 L² | 0.16 m² |
| Mean tracking error, seven tasks | 0.44–2.7 × 10^−3^ L | 0.09–0.54 mm |
| Figure-eight error, mean / maximum | 1.29 / 3.52 × 10^−3^ L | 0.26 / 0.70 mm |
| Figure-eight on SOFA beams, mean | 3.0 × 10^−3^ L | 0.60 mm |
| Figure-eight, robot 10% stiffer than model, mean (PD, PID) | 37, 42 × 10^−3^ L | 7.3, 8.5 mm |
| Payload angle error, maximum | 0.35° | 0.35° |
| Fastest lap: peak speed, mean error | 1.30 L s^−1^, 5.2 × 10^−3^ L | 0.26 m s^−1^, 1.0 mm |
| Largest tendon tension in the tasks | 8.2 | 2.67 N |
| Peak error per 0.05 s push, linear up to 1.2 (0.39 N) | 0.036 L per unit | 22 mm per N |
| Braking a caught object as heavy as the catcher from the fastest speed (estimate) | – | 0.26 s over 34 mm at 0.33 N |
| **Margins** | | |
| Backbone strain at the largest task curvature (κL = 4.1) | *κh*/2 | 0.40% (allowable 0.49%) |
| Strand load at the largest tension | – | 0.6% of strength |
| Strand stretch at the largest tension | 0 (assumed) | 0.017% |
| Pose error if tendon stiffness is known to ±10% | – | 0.03 mm |
| Tip drift, one face in sunlight | 0.26 × 10^−3^ L | 0.05 mm |
| First bending frequency, arm without payload | – | 1.6 Hz |
| Twist stiffness from the two tendon rows, segment bent 60° (estimate) | – | 2.6 N m rad^−1^ per tendon (strips alone 0.010) |



# Methods

## Assumptions and units

The model rests on six assumptions^40^. (A1) Motion is planar and horizontal; any gravity is normal to the plane and carried by supports, as in orbit or on an air-bearing table. (A2) The backbone is a Kirchhoff rod: it does not stretch or shear, and its bending moment is *M* = *Bθ*′, with *θ* the tangent angle^24,41^. (A3) The arm is massless: its inertia is small next to the payload's and its vibrations are fast next to the payload's motion, so it is in static equilibrium at every instant. (A4) Tendons are inextensible, frictionless in the holes and taut (T ≥ *T*~min~ > 0). Each is built as two strands of equal tension in rows symmetric about the plane (Fig. 2a), so in the plane it acts as one tendon. (A5) Between disks each strand is a straight chord, whether or not it crosses the backbone's line, which it passes above or below the strip stack. (A6) Disks are rigid and thin, with their holes on the disk's normal line. Table 1 gives the units and default parameters.

Table: **Table 1 | Units and default parameters.** All quantities are non-dimensional except time.

| Quantity | Symbol | Unit | Default |
|----------------------------|--------------|--------------------|------------------------------|
| Length | *x*, *y*, *d*~k~ | Segment length *L* | *d* = (0.15, 0.20, 0.25) |
| Bending stiffness | *B*~i~ = *EI*~i~/EI₀ | Reference EI₀ | 1 |
| Force, tension | **n**, *T* | EI₀/*L*² | *T*~min~ = 0.1 |
| Moment | *M* | EI₀/*L* | – |
| Time | *t* | s | Control step 10 ms; plant step 1 ms |
| Payload mass | *m* | EI₀ s² *L*^−3^ | 0.1 |
| Payload rotational inertia | *I* | EI₀ s² *L*^−1^ | 0.009 |
| Payload damping | **c** = *α***M** | *α* in s^−1^ | *α* = 0.1 s^−1^ |

## One segment

Segment i starts clamped in the frame of disk i − 1, with x = y = θ = 0 and M = *M*~0~ at s = 0, and is integrated to *s* = 1 under equation (1) with constant internal force (*n*~x~, *n*~y~). Its end pose is **r**~i~ = (x(1), y(1), θ(1)) and its energy is

$$V_i = \frac{1}{2}\int_0^1 \frac{M(s)^2}{B_i}\,ds. \qquad (4)$$

At equilibrium a change of the end pose changes *V*~i~ by the work of the end loads (Castigliano's theorem), so the end wrench is **g**~i~ = ∂*V*~i~/∂**r**~i~ = (*n*~x~, *n*~y~, M(1)), and the segment stiffness is

$$\mathbf{K}_i = \frac{\partial \mathbf{g}_i}{\partial \mathbf{L}_i}\left(\frac{\partial \mathbf{r}_i}{\partial \mathbf{L}_i}\right)^{-1}. \qquad (5)$$

Both Jacobians come from the 12 variational equations integrated with (1). A segment of stiffness B under load **L** has the shape of the unit segment under **L**/B, so one integrator serves all segments. We use fourth-order Runge–Kutta with 25√|n| steps (200 to 4,000), because a large axial force makes boundary layers of width about |n|^−1/2^. One end pose can be held by more than one shape^42,43^. A shape is clamped-stable when the second variation of *V*~i~ is positive with both ends held^44^, which we test by counting negative eigenvalues of the discretised second variation^45^.

## Tendons and the chain

With **ν**(ψ) = (−sin ψ, cos ψ) the normal of a disk at pose **P**~j~ = (**p**~j~, *ψ*~j~), the holes of pair k sit at **h**~k,j~^±^ = **p**~j~ ± *d*~k~**ν**(*ψ*~j~) for j = 0, …, k. A tendon's length is the sum of its chords,

$$\lambda_k^{\pm} = \sum_{j=1}^{k}\left\|\mathbf{h}_{k,j}^{\pm} - \mathbf{h}_{k,j-1}^{\pm}\right\|, \qquad (6)$$

and an actuator holding tension *T* does work −T δλ, so the tendons add the potential *Σ*~k,±~ *T*~k~^±^λ~k~^±^. The Hessian of one chord **c** with unit vector **u** is (∂**c**)^T^(**I** − **uu**^T^)(∂**c**)/‖**c**‖ + **u**^T^∂²**c**. The first term is the positive sideways stiffness of a taut string. The second, from the holes turning with the disks, can be negative, so tension, co-contraction included, changes stability directly.

With the pose of disk i in the frame of disk i − 1, **r**~i~ = (**R**(*ψ*~i−1~)^T^(**p**~i~ − **p**~i−1~), *ψ*~i~ − *ψ*~i−1~), the arm's energy is

$$U(\mathbf{P};\mathbf{T}) = \sum_{i=1}^{n} V_i(\mathbf{r}_i) + \sum_{k=1}^{n}\left(T_k^{+}\lambda_k^{+} + T_k^{-}\lambda_k^{-}\right). \qquad (7)$$

Disk j (0 < j < n) is in equilibrium when **G**~j~ = ∂U/∂**P**~j~ = *Σ*~i~ **J**~ij~^T^**g**~i~ + Σ *T*~k~^±^ ∂*λ*~k~^±^/∂**P**~j~ = 0, with **J**~ij~ = ∂**r**~i~/∂**P**~j~. The wrench on the payload is **w** = −∂U/∂**X** with **X** = **P**~n~. We solve for the base loads **L** ∈ ℝ^3n^: integrating each segment gives **r**~i~, composition gives **P**, and the 3(*n* − 1) intermediate equilibria plus three payload pose equations make 3*n* equations. The Jacobian is exact, ∂**G**/∂**L** = **H**~geo~ ∂**P**/∂**L** + **J**~r~^T^ ∂**g**/∂**L**. Here **H**~geo~ collects the tendon Hessian and the curvature of the relative-pose map, and ∂**P**/∂**L** = **A**^−1^**B**, with **A** the derivative of the relative poses and **B** the segment Jacobians. Newton's method with backtracking on the largest residual^46^ solves the system, with the payload pose rows scaled by 10³ so that the force rows do not swamp them. A rest solve starts from a coarse discretised rod (20 elements per segment). An exactly straight segment has no finite chord stiffness, so its Hessian is reported as undefined. The compiled evaluation agrees with the Python assembly to 3 × 10^−15^.

## Stiffness and stability

Holding the payload at **X** and solving the chain gives **w** (the forward map). If the payload moves by δ**X**, the intermediate disks follow, δ**P**~I~ = −**H**~II~^−1^**H**~IX~δ**X**, and the wrench changes by δ**w** = −**K**~X~δ**X** with the Schur complement **K**~X~ = **H**~XX~ − **H**~XI~**H**~II~^−1^**H**~IX~. Here **H** is the Hessian of U, and I and X denote the intermediate disks and the payload. By Haynsworth's inertia additivity^27^, the number of unstable directions of the whole arm with the payload held equals the sum over the clamped segments plus that of **H**~II~. The arm's shape is therefore stable exactly when every segment is clamped-stable and **H**~II~ is positive definite. We use *λ*~min~(**H**~II~) as the stability margin, which falls to zero at a fold^44,47^. Separately, a payload left free under fixed tensions obeys **M**δ$\ddot{\mathbf{X}}$ + **K**~X~δ**X** = 0 and is open-loop stable only if **K**~X~ is positive definite. The tensions thus set both where the payload is pushed and how stiffly it is held, as with antagonistic muscles^48^.

## Tensions and the inverse map

The inverse map asks which tensions give a wrench **w** at pose **X**. With 3n loads and 2n tensions as unknowns and 3*n* + 3 equations, 2*n* − 3 directions are spare co-contractions. Writing each pair with one difference *D*~k~ removes n of them. With fixed totals^40^, *T*~k~^±^ = (*C*~k~ ± *D*~k~)/2. With minimal co-contraction, used for every result here, the slack side keeps *T*~min~ and the pulling side carries the difference,

$$T_k^{\pm} = T_{\min} + \tfrac{1}{2}\left(\sqrt{D_k^{2}+\varepsilon^{2}} \pm D_k\right), \qquad (8)$$

smoothed at *D*~k~ = 0 by ε = 0.05, with no upper limit. For *n* = 3 this leaves 12 equations in the 12 unknowns (**L**, **D**), solved by Newton's method. When only the payload position is prescribed (free orientation), the angle equation is dropped and the solutions form a one-parameter family. We take the member that minimises ½Σ(*D*~k~/*s*~k~)², moving along the Jacobian's null vector against the gradient and restoring the equations by minimum-norm Newton steps^49^. Four iterations run per control step, so the optimum is approached over successive steps. In this mode the moment demand is zero, because estimating the angular acceleration from past steps fed back into the chosen angle and diverged. In front of the base the arm can hold a payload bowed up or down. When the current solution is poor, the mirrored one is tried and taken if it needs 5% less tension, with a 0.3 s dwell, for |*y*| < 0.8 and *x* > 0 only.

## Payload dynamics and the plants

The payload obeys

$$\mathbf{M}\ddot{\mathbf{X}} = \mathbf{w}(\mathbf{X},\mathbf{T}) - \mathbf{c}\dot{\mathbf{X}} + \mathbf{w}_{\mathrm{ext}}, \qquad (9)$$

with **w** from the chain and **w**~ext~ the pushes, unknown to the controller. The damping belongs to the plant only. In the implicit model plant^23^ the time derivatives are replaced by the BDF-α formula, $\dot{\mathbf{X}} = c_0\mathbf{X} + \mathbf{X}_h$ and $\ddot{\mathbf{X}} = c_0\dot{\mathbf{X}} + \mathbf{V}_h$, with *c*~0~ = (1.5 + α)/(Δt(1 + α)), history terms from the last two steps, α = −0.2 and Δt = 1 ms. Each step is then one Newton solve in the base loads, with equation (9) as the payload's boundary condition, an exact Jacobian and linearly extrapolated loads as the start. It takes 1.25 iterations on average and 3 at most. The payload rows contain *c*~0~²**M X** ≈ 10^5^, which must cancel, and a nearly straight segment makes the first full step overshoot there. The line search therefore measures those rows as a position error, scaled by 10³/(*c*~0~²**M** + *c*~0~**c**), a form of the cancellation problem described by Till and colleagues. The explicit reference integrates equation (9) by RK4 with five equilibrium solves per 1 ms step.

The SOFA beam plant^33^ models each segment with 160 corotational beam elements (EI = 1, EA = 10^4^), clamped at the base and constrained to the plane, and each tendon with a SoftRobots cable constraint in force mode, routed hole to hole^34^. That force mode imposes an impulse, so a tension *T* is sent as *T* Δ*t*; otherwise the cables act 1,000 times too strongly. The rod's total mass is 0.015, with Rayleigh mass damping 0.1 and Δt = 1 ms. Each run starts with the payload held by a stiff, heavily damped spring for 1.5 s while the arm settles to SOFA's own equilibrium. Under constant tensions SOFA converges to the chain model at first order in element size: the model's payload wrench at SOFA's settled pose falls from 0.039 at 20 elements per segment to 0.006 at 160. The Cosserat plant uses the SOFA Cosserat plugin (v25.12) with constant-strain sections^35,36^ bending in the plane only, so the rod is exactly inextensible and unshearable like the elastica. It converges at the same order (wrench error 0.011, 0.006 and 0.003 at 10, 20 and 40 sections). Its mapped velocities disagreed with its positions, so the tip kinematics fed to the IMU are taken from positions.

## Controller

The feedforward solves the inverse map at **X**\* with **w**~ff~ = **M**$\ddot{\mathbf{X}}$\* (zero in quasi-static mode; force part only with free orientation). Equation (2) gives the feedback wrench with **K**~p~ = *ω*~n~², **K**~d~ = 2ζω~n~ and **K**~i~ = **K**~p~ω~i~ per axis. Write the inverse-map equations at the reference as **F**(**L**, **D**; **X**\*, **w**) = 0 with Jacobian **J** = ∂**F**/∂(**L**, **D**). A wrench change then needs **J**[δ**L**; δ**D**] = **b**, with **b** holding −**w**~fb~ in the wrench rows. We solve it with Tikhonov damping through the singular value decomposition **J** = Σσ~i~**u**~i~**v**~i~^T^,

$$\begin{bmatrix}\delta\mathbf{L}\\ \delta\mathbf{D}\end{bmatrix} = \sum_i \frac{\sigma_i}{\sigma_i^{2}+\mu^{2}}\left(\mathbf{u}_i^{\mathsf T}\mathbf{b}\right)\mathbf{v}_i,\qquad \mu = 10^{-6}\,\sigma_{\max}, \qquad (10)$$

and cap |δD~k~| ≤ ΔD~max~ = 2. For *σ*~i~ ≫ μ this is the exact inverse. With a condition number of about 7 × 10^4^, the smallest singular value is still about 14μ and its gain is cut by 0.5%, so the damping acts only near a fold. Per axis, with payload stiffness *k*~X~, the characteristic polynomial s³ + *K*~d~s² + (*K*~p~ + *k*~X~/m)s + *K*~i~ is stable (Routh–Hurwitz) when *K*~d~(*K*~p~ + *k*~X~/m) > *K*~i~ > 0. The default gains are *ω*~n~ = 5 rad s^−1^ in x and y and 15 rad s^−1^ in ψ, ζ = 1 and *ω*~i~ = 0.2ω~n~ (*K*~p~ = 25 s^−2^, *K*~d~ = 10 s^−1^, *K*~i~ = 25 s^−3^ in x and y), so the condition holds for *k*~X~ > −2.25. The integral wrench is clamped at ±0.5 per axis and stops accumulating while the tension correction is saturated. Control runs at 100 Hz, the plant and sensors at 1 kHz. A feedforward solution is accepted only if Newton converged within its budget, every T ≥ *T*~min~ and *λ*~min~(**H**~II~) > 0. Every tenth step, or every step once the margin is small, each segment's clamped stability is checked too. Trajectories start and stop with quintic timing, and a path follower picks its speed online from speed-up, coast and brake candidates. Live input is a velocity command with speed, acceleration and jerk limits, accepted only if the payload could also be held at rest there.

## State estimation

In the payload frame the accelerometer reads **f** = **R**(ψ)^T^$\ddot{\mathbf{p}}$ + **b**~a~ + **η**~a~ and the gyro ω = $\dot{\psi}$ + *b*~g~ + *η*~g~, at 1 kHz, with constant biases drawn once per run and white noise. Three grades use representative datasheet values: navigation (accelerometer noise 10 μg Hz^−1/2^ and bias 25 μg, gyro angle random walk 0.002° h^−1/2^ and bias 0.005° h^−1^), tactical (50 μg Hz^−1/2^, 300 μg, 0.1° h^−1/2^, 1° h^−1^) and consumer MEMS (150 μg Hz^−1/2^, 5 mg, 0.5° h^−1/2^, 20° h^−1^). They are converted to arm units with *L* = 0.2 m. Strapdown integration^31^ is trapezoidal in angle, acceleration and velocity; holding each sample constant over the step left a velocity bias that drifted the position by 0.18 L in 14 s. The six tendon lengths are read with white noise of 10^−5^ L (2 μm at L = 0.2 m). The length fix linearises the model lengths about the estimate, with the inner disks following the payload,

$$\mathbf{J}_\lambda = \frac{\partial\boldsymbol{\lambda}}{\partial\mathbf{P}_I}\left(-\mathbf{H}_{II}^{-1}\mathbf{H}_{IX}\right) + \frac{\partial\boldsymbol{\lambda}}{\partial\mathbf{X}},\qquad \delta\mathbf{X} = \left(\mathbf{J}_\lambda^{\mathsf T}\mathbf{J}_\lambda\right)^{-1}\mathbf{J}_\lambda^{\mathsf T}\left(\boldsymbol{\lambda}_{\mathrm{meas}} - \boldsymbol{\lambda}(\hat{\mathbf{X}})\right), \qquad (11)$$

and blends δ**X** into the IMU estimate as $\hat{\mathbf{X}} \leftarrow \hat{\mathbf{X}} + 2\zeta\omega_c\Delta t\,\delta\mathbf{X}$ and $\hat{\mathbf{V}} \leftarrow \hat{\mathbf{V}} + \omega_c^{2}\Delta t\,\delta\mathbf{X}$, a second-order complementary filter^32^ with *ω*~c~ = 3 rad s^−1^. With encoders only, the pose is predicted at constant velocity and corrected by an alpha–beta filter^50^ of bandwidth 60 rad s^−1^. Below about 40 rad s^−1^ its lag destabilises the 15 rad s^−1^ angle loop, and above about 80 rad s^−1^ the filter itself is unstable at 100 Hz. With the IMU only, the model's predicted acceleration at the estimate is compared with the measured one, **ν** = **a**~meas~ − **M**^−1^(**w**($\hat{\mathbf{X}}$, **T**) − **c**$\hat{\mathbf{V}}$) ≈ **M**^−1^**K**~X~($\hat{\mathbf{X}}$ − **X**). A damped least-squares step then corrects the position with gain 0.05, at most 0.002 L per step, skipping mismatches above 2 so that a push does not corrupt the estimate. This model-aided navigation^51^ cannot tell a steady unmodelled force from a position error.

## Web console and the runs

The console (console/server.py, standard-library Python with a static page) runs each simulation as a subprocess, `python -m bowstring.experiment <run_dir>`. The subprocess reads a flat configuration of every robot, model, controller, sensing and simulator parameter and writes the time series, arm frames and a summary. The robot (plant) and the controller's model can differ, which is how the mismatch runs were made. All report runs were submitted through the console's interface (POST /api/runs and /api/sweeps), eight at a time. Each is stored with its configuration under data/console/runs and can be replayed in the browser (Extended Data Fig. 1). The 87 runs were: 7 tasks with the baseline set-up; 3 sensing modes and 4 IMU-grade variants; 7 controller variants; 7 plant variants; and sweeps of lap time (8 values), robot stiffness B₁ with PID and with PD (9 each), robot payload mass with PID and with PD (7 each), push size with PID and with PD (6 each) and feedback bandwidth (7). Extended Data Table 2 lists every single run.

The position error is the distance from the plant's true payload position to the reference at the same instant, and the angle error likewise. The estimate bias is the distance from the true to the estimated position, and the control error that from the estimate to the reference. The controller time covers the feedforward, feedback and estimator correction in one 10 ms step. Runs used an Intel Core i7-12700 (20 threads) under Windows Subsystem for Linux 2, Python 3.12 with NumPy 2.5 and SciPy 1.18, SOFA 25.12 with SoftRobots and Cosserat v25.12, and C code compiled by GCC 16.

## Margins along the runs

For every stored frame (25 per second), the chain was re-solved at the true payload pose and the sent tensions, starting from loads balanced at the frame's disk poses, giving *λ*~min~(**H**~II~) and *λ*~min~(**K**~X~). Each segment was re-integrated to give its largest curvature |θ′|. A tendon's wrap angle is the sum of the turns between consecutive chords at the holes it passes, plus the turn from the base axis into its first chord. The capstan relation gives the tension at the anchor as T e^−μφ^ when the tendon slips towards the motor^13,37^.

## Sample design

The sample design has *L* = 0.2 m and two unidirectional carbon-fibre strips of width *b* = 10 mm with a 4 mm gap (T700 fibre, cyanate-ester matrix: E = 135 GPa, ρ = 1,550 kg m^−3^, fatigue strength *σ*~f~ about 1,000 MPa at 10^7^ cycles, expansion α = 0.3 × 10^−6^ K^−1^ along the fibres, conductivity k = 0.7 W m^−1^ K^−1^ through the thickness). The design curvature is *κ*~d~ = 1.25 × 4.09/L = 25.5 m^−1^ and the allowable strain amplitude *ε*~a~ = *σ*~f~/(1.5E). Then

$$h = \frac{2\varepsilon_a}{\kappa_d},\quad EI_0 = \frac{2Ebh^{3}}{12},\quad F_0 = \frac{EI_0}{L^{2}},\quad m_{\mathrm{eq}} = 0.1\,\frac{EI_0}{L^{3}}\,\mathrm{s}^{2},\quad m_{\mathrm{arm}} = 2\rho b h\,(3L). \qquad (12)$$

With the payload mass *m*~eq~ the simulated dynamics apply unchanged, in seconds; with a heavier payload *m*~p~ every time stretches by (*m*~p~/*m*~eq~)^1/2^. At fixed b, substituting h gives *F*~0~ ∝ Eε~a~³/*κ*~d~³. The first bending frequency of the arm without payload, clamped at the base, is *f*~1~ = (1.875²/2π)(EI₀/(μ(3L)^4^))^1/2^ with μ = 2ρbh. A face in sunlight absorbs q = 0.5 × 1,361 W m^−2^ (absorptance 0.5, bare); the through-thickness gradient bends the strip with curvature *κ*~th~ = αq/k^52^, independent of h, and moves the tip by *κ*~th~(3L)²/2. Each tendon is two Kevlar 49 strands (E = 112 GPa, strength 3,000 MPa) of 0.3 mm diameter, a practical minimum for handling and wear, in rows at *z*~r~ = ±20 mm; each carries half the tension, and strength alone would need 0.04 mm at a safety factor of 3. Twisting disk j by α about the backbone moves a hole at ±*z*~r~ by ∓*z*~r~α along the disk normal **ν**~j~, so the two strands change length by ∓*z*~r~α(**u**·**ν**~j~), with **u** the chord direction. Both strands wind on one drum, which cannot take up the difference, so they resist the twist with stiffness 2(EA/*λ*~d~)*z*~r~²(**u**·**ν**~j~)² per tendon, *λ*~d~ being the drum-to-anchor length. With EA = 7.9 kN, *λ*~d~ = 0.6 m and a 60° segment bend (**u**·**ν**~j~ ≈ sin 30°), this is 2.6 N m rad^−1^, against 2Gbh³/(3L) = 0.01 N m rad^−1^ for the strips in torsion (G = 5 GPa). On the slack side of a pair, where each strand carries *T*~min~/2 ≈ 0.016 N, a twist of about 0.01° already slackens one strand, and the other then resists alone at half this stiffness. In a straight segment **u**·**ν**~j~ = 0, and only the strips and the strands' sideways pull resist. The catching estimate takes an object as heavy as the catcher moving at v = 0.26 m s^−1^, braked by a constant force *F*~0~: time 2m~eq~v/*F*~0~ and distance vt/2. The pose error from an uncertain tendon stiffness uses a mean tendon length of 2L and the scan's sensitivity of about 5 L of pose per L of tendon length. Properties are representative handbook and datasheet values, not qualified allowables. Physical values of the console results are the non-dimensional ones times L for lengths and EI₀/L² for forces.

## Statistics and reproducibility

The simulations are deterministic. IMU and encoder noise come from fixed seeds, so each set-up was run once and no confidence intervals are given. Variation across noise realisations, manufacturing tolerances and parameter uncertainty was not sampled. The workspace and stability maps come from a deterministic grid scan of 64,000 tension sets.

To reproduce the results, install the environment (environment.yml), check the compiled code and the real-time solver with `python tests/test_realtime.py`, start the console with `bash console/run.sh` and submit the run matrix with `python report/src/submit_runs.py` (it stores the run identifiers in report/src/manifest.json). Then `report/src/margins.py` and `report/src/sample_design.py` compute the margins and the sample design, `report/src/fig1.py` to `fig10.py` draw the figures, and `report/build/build_docx.py` builds this document. The SOFA runs need the separate SOFA environment described in the repository.

## Data availability

The run outputs (configurations, time series and arm frames of all 87 console runs, about 165 MB) and the scan files behind Fig. 3 are regenerable with the code and are available from the corresponding author.

## Code availability

The model, controller, console, figure scripts and this document's build are at https://github.com/grraxx/bowstring_arm^53^.

# Discussion

An exact model of the bowstring arm is fast and well conditioned enough to invert online at 100 Hz. Tension alone cannot hold a payload in front of the arm, but feedback that never leaves the feedforward's equilibrium branch tracks to about 10^−3^ segment lengths on the model plant and 3 × 10^−3^ on an independent finite-element plant.

These results are from simulation only. The model plant shares the controller's model. The SOFA plants have independent mechanics but the same idealised tendons: inextensible, frictionless and with thin disks. The massless-arm assumption held on SOFA at a rod-to-payload mass ratio of 0.15 with encoders and IMU, but not with encoders alone, because the disks vibrate and the encoder fix reads the vibration as payload motion. The motion is planar (the second tendon row and the roll joint of Fig. 9 are proposals, not simulated), the inverse map is square only for three segments, the stability argument of equation (3) freezes **K**~X~ and assumes perfect state, and each set-up was run once with fixed noise seeds. We accepted these limits because the first question was whether exact mechanics and online control are compatible at all. Supplementary Table 1 lists each design choice, the alternatives weighed and why each was not taken further.

**More segments.** More segments add reach and alternating bends along the arm (Fig. 10a), which threading through a cluttered bay needs. One chain evaluation grows only from about 60 μs for three segments to about 105 μs for six (Fig. 10b). The real change is that the inverse map gains *n* − 3 spare directions: co-contractions that keep the payload wrench but change the arm's shape and stiffness. They can be resolved by the reduced-gradient method already used here for the free payload angle^49^, with an objective that weighs tension, payload stiffness, stability margin and clearance from obstacles. With four or more segments this allows whole-arm shape control, keeping the intermediate disks away from equipment.

**A more robust, space-ready controller.** The results point to four steps. First, estimate segment stiffness online, since a 10% error in B₁ or B₂ costs more than any other model error^54^, or give the estimate an absolute fix, such as a camera on the servicer viewing a fiducial on the payload. Second, replace hand-tuned gains and fallbacks with a gain-scheduled or model-predictive law that respects tension and stability limits explicitly^55,56^, and prove stability with the estimator in the loop, for example by contraction analysis^57^. Third, add the hardware effects the model omits: a friction-aware tension map, conditional integration triggered by push detection, and fault detection, isolation and recovery for a slack, broken or stuck tendon, assessed by failure-mode, effects and criticality analysis^58^. Fourth, fit the computation to flight processors, which are one to two orders of magnitude slower than a desktop core^59^, so the 1.1 ms mean step would no longer fit in 10 ms. The options are lower control rates (the payload's bandwidth is only 5–15 rad s^−1^), precomputed segment tables, fixed-iteration solvers and programmable-logic acceleration.

**Sample design.** The carbon-fibre and Kevlar arm of Table 2 shows the physical scale: mean tracking errors below 0.6 mm for a 163 g payload, with tensions below 3 N. Its backbone strain and tendon loads leave margin, so for hardware the open items are friction at the holes, stiffness calibration and the space environment, not strength. With a roll joint (Fig. 9) the same arm covers a solid of revolution; catching drifting objects, which needs a prediction of the object's path and a planner for the meeting point, is the next case to simulate.

![**Fig. 10 | More segments.** **a**, Rest shapes from the chain model for three, four and five segments of the same total length (drawn at scale 3/n). Light, a plain curl (last pair only). Dark, with tendons: alternating pulls give an S-shape, with more inflections for more segments (tension differences (1.0, −1.5, 2.0), (2.5, −3.5, 3.0, −1.0) and (1.5, −2.5, 2.5, −2.0, 0.8) EI₀/L²). The inverse map has 3*n* + 3 equations and 4*n* unknowns, so *n* − 3 spare directions. **b**, Time for one chain evaluation (compiled, one core) against the number of segments.](figures/fig10_segments.png){width=100%}

# References

::: {custom-style="Bibliography"}
1. Flores-Abad, A., Ma, O., Pham, K. & Ulrich, S. A review of space robotics technologies for on-orbit servicing. *Prog. Aerosp. Sci.* **68**, 1–26 (2014).
2. Yoshida, K. Achievements in space robotics. *IEEE Robot. Autom. Mag.* **16**, 20–28 (2009).
3. Papadopoulos, E., Aghili, F., Ma, O. & Lampariello, R. Robotic manipulation and capture in space: a survey. *Front. Robot. AI* **8**, 686723 (2021).
4. Reed, B. B., Smith, R. C., Naasz, B. J., Pellegrino, J. F. & Bacon, C. E. The Restore-L servicing mission. In *AIAA SPACE 2016* AIAA 2016-5478 (AIAA, 2016).
5. Robinson, G. & Davies, J. B. C. Continuum robots – a state of the art. In *Proc. IEEE Int. Conf. Robotics and Automation* Vol. 4, 2849–2854 (IEEE, 1999).
6. Walker, I. D. Continuous backbone “continuum” robot manipulators. *ISRN Robot.* **2013**, 726506 (2013).
7. Webster, R. J. III & Jones, B. A. Design and kinematic modeling of constant curvature continuum robots: a review. *Int. J. Robot. Res.* **29**, 1661–1683 (2010).
8. Burgner-Kahrs, J., Rucker, D. C. & Choset, H. Continuum robots for medical applications: a survey. *IEEE Trans. Robot.* **31**, 1261–1280 (2015).
9. Russo, M. et al. Continuum robots: an overview. *Adv. Intell. Syst.* **5**, 2200367 (2023).
10. Mehling, J. S., Diftler, M. A., Chu, M. & Valvo, M. A minimally invasive tendril robot for in-space inspection. In *Proc. 1st IEEE/RAS-EMBS Int. Conf. Biomedical Robotics and Biomechatronics* 690–695 (IEEE, 2006).
11. Dong, X. et al. Development of a slender continuum robotic system for on-wing inspection/repair of gas turbine engines. *Robot. Comput. Integr. Manuf.* **44**, 218–229 (2017).
12. Camarillo, D. B., Milne, C. F., Carlson, C. R., Zinn, M. R. & Salisbury, J. K. Mechanics modeling of tendon-driven continuum manipulators. *IEEE Trans. Robot.* **24**, 1262–1273 (2008).
13. Gao, A., Zou, Y., Wang, Z. & Liu, H. A general friction model of discrete interactions for tendon actuated dexterous manipulators. *J. Mech. Robot.* **9**, 041019 (2017).
14. Rao, P., Peyron, Q., Lilge, S. & Burgner-Kahrs, J. How to model tendon-driven continuum robots and benchmark modelling performance. *Front. Robot. AI* **7**, 630245 (2021).
15. Ashwin, K. P., Mahapatra, S. K. & Ghosal, A. Profile and contact force estimation of cable-driven continuum robots in presence of obstacles. *Mech. Mach. Theory* **164**, 104404 (2021).
16. Rone, W. S. & Ben-Tzvi, P. Mechanics modeling of multisegment rod-driven continuum robots. *J. Mech. Robot.* **6**, 041006 (2014).
17. Rucker, D. C. & Webster, R. J. III. Statics and dynamics of continuum robots with general tendon routing and external loading. *IEEE Trans. Robot.* **27**, 1033–1044 (2011).
18. Oliver-Butler, K., Till, J. & Rucker, C. Continuum robot stiffness under external loads and prescribed tendon displacements. *IEEE Trans. Robot.* **35**, 403–419 (2019).
19. Camarillo, D. B., Carlson, C. R. & Salisbury, J. K. Configuration tracking for continuum manipulators with coupled tendon drive. *IEEE Trans. Robot.* **25**, 798–808 (2009).
20. Gravagne, I. A., Rahn, C. D. & Walker, I. D. Large deflection dynamics and control for planar continuum robots. *IEEE/ASME Trans. Mechatron.* **8**, 299–307 (2003).
21. Della Santina, C., Katzschmann, R. K., Bicchi, A. & Rus, D. Model-based dynamic feedback control of a planar soft robot: trajectory tracking and interaction with the environment. *Int. J. Robot. Res.* **39**, 490–513 (2020).
22. George Thuruthel, T., Ansari, Y., Falotico, E. & Laschi, C. Control strategies for soft robotic manipulators: a survey. *Soft Robot.* **5**, 149–163 (2018).
23. Till, J., Aloi, V. & Rucker, C. Real-time dynamics of soft and continuum robots based on Cosserat rod models. *Int. J. Robot. Res.* **38**, 723–746 (2019).
24. Antman, S. S. *Nonlinear Problems of Elasticity* 2nd edn (Springer, 2005).
25. Levien, R. *The Elastica: A Mathematical History*. Technical Report UCB/EECS-2008-103 (Univ. California, Berkeley, 2008).
26. Rybus, T. & Seweryn, K. Planar air-bearing microgravity simulators: review of applications, existing solutions and design parameters. *Acta Astronaut.* **120**, 239–259 (2016).
27. Haynsworth, E. V. Determination of the inertia of a partitioned Hermitian matrix. *Linear Algebra Appl.* **1**, 73–81 (1968).
28. Wampler, C. W. II. Manipulator inverse kinematic solutions based on vector formulations and damped least-squares methods. *IEEE Trans. Syst. Man Cybern.* **16**, 93–101 (1986).
29. Nakamura, Y. & Hanafusa, H. Inverse kinematic solutions with singularity robustness for robot manipulator control. *J. Dyn. Syst. Meas. Control* **108**, 163–171 (1986).
30. Åström, K. J. & Hägglund, T. *PID Controllers: Theory, Design, and Tuning* 2nd edn (Instrument Society of America, 1995).
31. Titterton, D. H. & Weston, J. L. *Strapdown Inertial Navigation Technology* 2nd edn (IEE, 2004).
32. Higgins, W. T. A comparison of complementary and Kalman filtering. *IEEE Trans. Aerosp. Electron. Syst.* **AES-11**, 321–325 (1975).
33. Faure, F. et al. SOFA: a multi-model framework for interactive physical simulation. In *Soft Tissue Biomechanical Modeling for Computer Assisted Surgery* (ed. Payan, Y.) 283–321 (Springer, 2012).
34. Coevoet, E. et al. Software toolkit for modeling, simulation, and control of soft robots. *Adv. Robot.* **31**, 1208–1224 (2017).
35. Renda, F., Boyer, F., Dias, J. & Seneviratne, L. Discrete Cosserat approach for multisection soft manipulator dynamics. *IEEE Trans. Robot.* **34**, 1518–1533 (2018).
36. Adagolodjo, Y., Renda, F. & Duriez, C. Coupling numerical deformable models in global and reduced coordinates for the simulation of the direct and the inverse kinematics of soft robots. *IEEE Robot. Autom. Lett.* **6**, 3910–3917 (2021).
37. Kato, T., Okumura, I., Song, S.-E., Golby, A. J. & Hata, N. Tendon-driven continuum robot for endoscopic surgery: preclinical development and validation of a tension propagation model. *IEEE/ASME Trans. Mechatron.* **20**, 2252–2263 (2015).
38. Banks, B. A., de Groh, K. K. & Miller, S. K. *Low Earth Orbital Atomic Oxygen Interactions with Spacecraft Materials*. NASA/TM-2004-213400 (NASA Glenn Research Center, 2004).
39. ASTM International. *Standard Test Method for Total Mass Loss and Collected Volatile Condensable Materials from Outgassing in a Vacuum Environment*. ASTM E595-15(2021) (ASTM International, 2021).
40. Bendale, G. Trajectory tracking of a payload with a bowstring tendon-driven elastica arm. Course report, ME246 Introduction to Robotics (2026).
41. Kirchhoff, G. Ueber das Gleichgewicht und die Bewegung eines unendlich dünnen elastischen Stabes. *J. Reine Angew. Math.* **56**, 285–313 (1859).
42. Bretl, T. & McCarthy, Z. Mechanics and quasi-static manipulation of planar elastic kinematic chains. *IEEE Trans. Robot.* **29**, 1–14 (2013).
43. Bretl, T. & McCarthy, Z. Quasi-static manipulation of a Kirchhoff elastic rod based on a geometric analysis of equilibrium configurations. *Int. J. Robot. Res.* **33**, 48–68 (2014).
44. Maddocks, J. H. Stability and folds. *Arch. Ration. Mech. Anal.* **99**, 301–328 (1987).
45. Bendale, G. Clamped elastica: mapping the snap surface. Source code, https://github.com/grraxx/elastica (2026).
46. Nocedal, J. & Wright, S. J. *Numerical Optimization* 2nd edn (Springer, 2006).
47. Till, J. & Rucker, D. C. Elastic stability of Cosserat rods and parallel continuum robots. *IEEE Trans. Robot.* **33**, 718–733 (2017).
48. Hogan, N. Adaptive control of mechanical impedance by coactivation of antagonist muscles. *IEEE Trans. Autom. Control* **29**, 681–690 (1984).
49. Liégeois, A. Automatic supervisory control of the configuration and behavior of multibody mechanisms. *IEEE Trans. Syst. Man Cybern.* **7**, 868–871 (1977).
50. Kalata, P. R. The tracking index: a generalized parameter for α–β and α–β–γ target trackers. *IEEE Trans. Aerosp. Electron. Syst.* **AES-20**, 174–182 (1984).
51. Koifman, M. & Bar-Itzhack, I. Y. Inertial navigation system aided by aircraft dynamics. *IEEE Trans. Control Syst. Technol.* **7**, 487–493 (1999).
52. Gilmore, D. G. (ed.) *Spacecraft Thermal Control Handbook Vol. 1: Fundamental Technologies* 2nd edn (Aerospace Press/AIAA, 2002).
53. Bendale, G. bowstring_arm: simulation, control and live console for a bowstring tendon-driven elastica arm. Source code, https://github.com/grraxx/bowstring_arm (2026).
54. Slotine, J.-J. E. & Li, W. *Applied Nonlinear Control* (Prentice Hall, 1991).
55. Rawlings, J. B., Mayne, D. Q. & Diehl, M. M. *Model Predictive Control: Theory, Computation, and Design* 2nd edn (Nob Hill, 2017).
56. Zhou, K. & Doyle, J. C. *Essentials of Robust Control* (Prentice Hall, 1998).
57. Lohmiller, W. & Slotine, J.-J. E. On contraction analysis for non-linear systems. *Automatica* **34**, 683–696 (1998).
58. ECSS Secretariat. *Space Product Assurance: Failure Modes, Effects (and Criticality) Analysis (FMEA/FMECA)*. ECSS-Q-ST-30-02C (ESA-ESTEC, 2009).
59. Lentaris, G. et al. High-performance embedded computing in space: evaluation of platforms for vision-based navigation. *J. Aerosp. Inf. Syst.* **15**, 178–192 (2018).
60. Merstallinger, A., Sales, M., Semerad, E. & Dunn, B. D. *Assessment of Cold Welding between Separable Contact Surfaces due to Impact and Fretting under Vacuum*. ESA STM-279 (ESA Communications, 2009).
:::

# Acknowledgements

[To be completed.]

# Author contributions

G.B. conceived the arm, developed the model, controller and console, ran the simulations and wrote the paper.

# Competing interests

The author declares no competing interests.



# Extended Data

![**Extended Data Fig. 1 | The web console used for every experiment.** Headless-browser captures of the console at http://localhost:8765. **a**, Replay of the baseline figure-eight at t = 9 s: summary numbers (errors against the simulator's true state), the arm with tendon widths proportional to tension, the reference and payload paths, and synchronised plots of position and estimate error, payload angle and the six tensions. The left panel holds every robot, model, controller, sensing and simulator parameter; the right rail lists runs with their mean errors. **b**, Compare view of the four sensing modes on the figure-eight, with the parameters that differ from the first run. The Live tab (not shown) drives the same closed loop in real time from a keyboard or gamepad on the model plant.](figures/ed1_console.png){width=100%}

Table: **Extended Data Table 1 | Failure modes, how they are detected and avoided, and what this study shows.** Non-dimensional units (L, EI₀/L²) unless stated. The last column gives why each mode was not studied further here.

| Failure mode | Mechanism | Detection and prevention | Evidence in this study | Not addressed further because |
|---------------------|----------------------------|----------------------------------|-----------------------------|--------------------------|
| **Mechanics** | | | | |
| Payload drifts away | Under fixed tensions the payload sits on an unstable equilibrium (**K**~X~ not positive definite), mostly in front of the base | Feedback with *m* *ω*~n~² above the most negative stiffness; check **K**~X~ every step; live input accepted only where the payload could be held at rest | Unstable for 75–100% of fixed-angle tasks; open loop diverged at 8.7 s; loop margin 2.5 against −0.79 | A proof with **K**~X~ varying along the path and the estimator in the loop is open |
| Snap-through | *λ*~min~(**H**~II~) reaches zero at a fold and the arm jumps branch | Reject steps with a non-positive margin; check each segment every tenth step (the inverse map does not flag folds) | Margin above 2.8 in every task; folds mapped (Fig. 3c) | Recovery after a snap not designed |
| Branch jump in the controller | A nonlinear re-solve near a fold converges to another posture | Feedback as a linear correction only; posture switch only for a 5% gain with 0.3 s dwell | Earlier designs: a tension jumped to 12 and the arm snapped | Switch thresholds hand-tuned |
| Disk collision, chord collapse | The two holes of a pair coincide near a 173° segment bend; the tendon direction becomes singular | Bend limit in planning; more spacer disks per segment | Largest bend 140° | Disks modelled as thin, so their collision is not |
| Backbone yield or fatigue | Strain *κh*/2 exceeds the allowable | Strip thickness from the design curvature; curvature limit in planning | Largest κL = 4.1, always segment 2; sample design: strain 0.40% against 0.49% allowable | Allowables are handbook values, not test data |
| Twist of the arm | Out-of-plane loads (for example from a roll joint) or unequal strands twist the strips | Two strand rows at ±20 mm on a shared drum; stacked strips | Estimate: 2.6 N m rad^−1^ per tendon at a 60° bend, 0.01 for the strips | Planar model: no twist degree of freedom |
| Buckling | Co-contraction compresses the arm | Minimal co-contraction: compression only as bending needs | Straight arm buckles at 3–4 per pair under fixed totals | Out-of-plane and torsional buckling of the strips not analysed |
| **Tendons** | | | | |
| Tension lost to friction | Capstan loss e^−μφ^ over the wrap at the holes | Rolling elements or low-friction liners; friction-aware tension map; tension sensing at the anchor | Wraps of 99–142°: 16–22% at μ = 0.1, about 2% at μ = 0.01 | No plant models friction; needs hardware |
| Slack tendon or derailment | Tension below *T*~min~; a strand leaves its hole or catches a strip edge | Pretension *T*~min~ = 0.1; flared holes; detect by motor current or encoder | Never below *T*~min~ in the runs | Slack during violent pushes not studied |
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

Table: **Extended Data Table 2 | Every single console run.** Figure-eight unless the task is named; baseline set-up (model plant, implicit, navigation-grade IMU and encoders, PID) except as stated. Errors against the plant's true state. The sweeps behind Figs. 6e,f and 7 are plotted in full.

| Run | Mean error (10^−3^ L) | Max error (10^−3^ L) | Max angle error (°) | Max tension | Controller (ms, mean / 99%) | Outcome |
|----------------------------|-----|-----|-----|-----|-------|------------|
| Figure-eight, baseline | 1.29 | 3.52 | 0.01 | 8.01 | 1.1 / 2.4 | completed |
| Waiter (rounded rectangle) | 1.48 | 2.87 | 0.03 | 8.22 | 1.1 / 2.4 | completed |
| Wrist | 0.44 | 0.82 | 0.35 | 7.49 | 1.1 / 2.4 | completed |
| Writing, payload aimed | 1.01 | 3.45 | 0.21 | 7.94 | 1.1 / 2.4 | completed |
| Circle, free angle, 16 s | 2.05 | 3.82 | 0.26 | 4.94 | 2.3 / 4.2 | completed |
| Hold, three pushes 0.4 | 2.70 | 13.96 | 0.35 | 7.25 | 0.8 / 2.0 | completed |
| Line | 0.81 | 1.74 | 0.01 | 7.04 | 1.0 / 2.4 | completed |
| Perfect state | 1.24 | 3.38 | 0.01 | 8.01 | 1.1 / 2.4 | completed |
| IMU only | 2.63 | 8.88 | 0.02 | 8.01 | 1.1 / 2.4 | completed |
| Encoders only | 1.75 | 5.21 | 0.01 | 8.01 | 1.1 / 2.4 | completed |
| PD, robot 10% stiffer | 36.66 | 73.70 | 2.70 | 8.60 | 1.1 / 2.4 | completed |
| PID, robot 10% stiffer | 42.41 | 88.00 | 1.36 | 9.23 | 1.1 / 2.4 | completed |
| PID, static feedforward, robot 10% stiffer | 43.26 | 93.76 | 1.33 | 9.28 | 1.1 / 2.3 | completed |
| PD, perfect state, robot 10% stiffer | 61.29 | 121.43 | 1.07 | 8.39 | 1.1 / 2.4 | completed |
| PID, perfect state, robot 10% stiffer | 14.83 | 52.72 | 0.81 | 8.75 | 1.1 / 2.4 | completed |
| PD | 1.17 | 3.57 | 0.02 | 8.01 | 1.1 / 2.4 | completed |
| PID, static feedforward | 6.37 | 23.65 | 0.07 | 8.06 | 1.1 / 2.4 | completed |
| Model plant, explicit RK4 | 1.46 | 3.67 | 0.02 | 8.01 | 1.2 / 2.5 | completed |
| SOFA beams, PID | 3.02 | 6.79 | 0.09 | 8.08 | 1.5 / 5.8 | completed |
| SOFA beams, PD | 7.19 | 16.36 | 0.10 | 8.11 | 1.6 / 6.4 | completed |
| SOFA beams, perfect state | 2.20 | 6.05 | 0.08 | 8.11 | 1.6 / 6.3 | completed |
| SOFA beams, IMU only | 142.58 | 422.64 | 0.96 | 7.84 | 1.7 / 7.4 | completed |
| SOFA Cosserat, PID | 14.16 | 29.30 | 0.43 | 8.04 | 1.5 / 5.6 | completed |
| SOFA Cosserat, perfect state | 2.85 | 8.52 | 0.28 | 8.09 | 1.6 / 6.0 | completed |
| Tactical IMU + encoders | 1.85 | 4.67 | 0.03 | 8.01 | 1.1 / 2.4 | completed |
| Consumer IMU + encoders | 16.75 | 37.28 | 0.21 | 8.02 | 1.2 / 2.6 | completed |
| Tactical IMU only | 29.84 | 97.75 | 0.17 | 8.02 | 1.2 / 2.6 | completed |
| Consumer IMU only | 618.43 | 1494.71 | 36.25 | 7.39 | 1.2 / 2.6 | lost at 5.8 s |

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

**Environment.** Thermal cycling over roughly −100 to +120 °C and gradients between sunlight and eclipse; outgassing, cold welding and lubricant loss in vacuum^39,60^; radiation, which favours keeping electronics in the base; atomic oxygen in low Earth orbit, which erodes polymers^38^.

**Operations.** Ground testing under gravity, which needs air-bearing support for a planar arm^26^; calibration of stiffness and offsets before and during a mission; fault management for a lost tendon or motor; computation on space-grade processors^59^.

## 3. A path to a flight-like demonstrator

1. Build the sample design (L = 0.2 m, carbon-fibre strips, Kevlar tendons) with rolling-element disks on a planar air-bearing table, with motor encoders, tension sensors at the anchors and a payload IMU.
2. Identify hole friction, segment stiffness and hole offsets, and compare the measured statics with the chain model, as was done here against SOFA.
3. Close the loop with this controller, with an external camera as ground truth, and add online stiffness calibration and a friction-aware tension map.
4. Test in thermal vacuum for outgassing, thermal drift, tendon wear and cold welding over many cycles.
5. Inject faults (a slack tendon, a stuck motor, a dropped IMU) and develop fault detection, isolation and recovery.
6. Extend to four or more segments, add the roll joint of Fig. 9 for spatial motion, and test catching drifting objects.
