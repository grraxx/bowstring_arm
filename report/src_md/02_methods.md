
# Methods

## Assumptions and units

The model rests on six assumptions{{bendale2026a}}. (A1) Motion is planar and horizontal; any gravity is normal to the plane and carried by supports, as in orbit or on an air-bearing table. (A2) The backbone is a Kirchhoff rod: it does not stretch or shear, and its bending moment is M = Bθ′, with θ the tangent angle{{antman2005,kirchhoff1859}}. (A3) The arm is massless: its inertia is small next to the payload's and its vibrations are fast next to the payload's motion, so it is in static equilibrium at every instant. (A4) Tendons are inextensible, frictionless in the holes and taut (T ≥ T~min~ > 0). Each is built as two strands of equal tension in rows symmetric about the plane (Fig. 2a), so in the plane it acts as one tendon. (A5) Between disks each strand is a straight chord, whether or not it crosses the backbone's line, which it passes above or below the strip stack. (A6) Disks are rigid and thin, with their holes on the disk's normal line. Table 1 gives the units and default parameters.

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

Segment i starts clamped in the frame of disk i − 1, with x = y = θ = 0 and M = M~0~ at s = 0, and is integrated to s = 1 under equation (1) with constant internal force (n~x~, n~y~). Its end pose is **r**~i~ = (x(1), y(1), θ(1)) and its energy is

$$V_i = \frac{1}{2}\int_0^1 \frac{M(s)^2}{B_i}\,ds. \qquad (4)$$

At equilibrium a change of the end pose changes V~i~ by the work of the end loads (Castigliano's theorem), so the end wrench is **g**~i~ = ∂V~i~/∂**r**~i~ = (n~x~, n~y~, M(1)), and the segment stiffness is

$$\mathbf{K}_i = \frac{\partial \mathbf{g}_i}{\partial \mathbf{L}_i}\left(\frac{\partial \mathbf{r}_i}{\partial \mathbf{L}_i}\right)^{-1}. \qquad (5)$$

Both Jacobians come from the 12 variational equations integrated with (1). A segment of stiffness B under load **L** has the shape of the unit segment under **L**/B, so one integrator serves all segments. We use fourth-order Runge–Kutta with 25√|n| steps (200 to 4,000), because a large axial force makes boundary layers of width about |n|^−1/2^. One end pose can be held by more than one shape{{bretl2013,bretl2014}}. A shape is clamped-stable when the second variation of V~i~ is positive with both ends held{{maddocks1987}}, which we test by counting negative eigenvalues of the discretised second variation{{bendale2026b}}.

## Tendons and the chain

With **ν**(ψ) = (−sin ψ, cos ψ) the normal of a disk at pose **P**~j~ = (**p**~j~, ψ~j~), the holes of pair k sit at **h**~k,j~^±^ = **p**~j~ ± d~k~**ν**(ψ~j~) for j = 0, …, k. A tendon's length is the sum of its chords,

$$\lambda_k^{\pm} = \sum_{j=1}^{k}\left\|\mathbf{h}_{k,j}^{\pm} - \mathbf{h}_{k,j-1}^{\pm}\right\|, \qquad (6)$$

and an actuator holding tension T does work −T δλ, so the tendons add the potential Σ~k,±~ T~k~^±^λ~k~^±^. The Hessian of one chord **c** with unit vector **u** is (∂**c**)^T^(**I** − **uu**^T^)(∂**c**)/‖**c**‖ + **u**^T^∂²**c**. The first term is the positive sideways stiffness of a taut string. The second, from the holes turning with the disks, can be negative, so tension, co-contraction included, changes stability directly.

With the pose of disk i in the frame of disk i − 1, **r**~i~ = (**R**(ψ~i−1~)^T^(**p**~i~ − **p**~i−1~), ψ~i~ − ψ~i−1~), the arm's energy is

$$U(\mathbf{P};\mathbf{T}) = \sum_{i=1}^{n} V_i(\mathbf{r}_i) + \sum_{k=1}^{n}\left(T_k^{+}\lambda_k^{+} + T_k^{-}\lambda_k^{-}\right). \qquad (7)$$

Disk j (0 < j < n) is in equilibrium when **G**~j~ = ∂U/∂**P**~j~ = Σ~i~ **J**~ij~^T^**g**~i~ + Σ T~k~^±^ ∂λ~k~^±^/∂**P**~j~ = 0, with **J**~ij~ = ∂**r**~i~/∂**P**~j~. The wrench on the payload is **w** = −∂U/∂**X** with **X** = **P**~n~. We solve for the base loads **L** ∈ ℝ^3n^: integrating each segment gives **r**~i~, composition gives **P**, and the 3(n − 1) intermediate equilibria plus three payload pose equations make 3n equations. The Jacobian is exact, ∂**G**/∂**L** = **H**~geo~ ∂**P**/∂**L** + **J**~r~^T^ ∂**g**/∂**L**. Here **H**~geo~ collects the tendon Hessian and the curvature of the relative-pose map, and ∂**P**/∂**L** = **A**^−1^**B**, with **A** the derivative of the relative poses and **B** the segment Jacobians. Newton's method with backtracking on the largest residual{{nocedal2006}} solves the system, with the payload pose rows scaled by 10³ so that the force rows do not swamp them. A rest solve starts from a coarse discretised rod (20 elements per segment). An exactly straight segment has no finite chord stiffness, so its Hessian is reported as undefined. The compiled evaluation agrees with the Python assembly to 3 × 10^−15^.

## Stiffness and stability

Holding the payload at **X** and solving the chain gives **w** (the forward map). If the payload moves by δ**X**, the intermediate disks follow, δ**P**~I~ = −**H**~II~^−1^**H**~IX~δ**X**, and the wrench changes by δ**w** = −**K**~X~δ**X** with the Schur complement **K**~X~ = **H**~XX~ − **H**~XI~**H**~II~^−1^**H**~IX~. Here **H** is the Hessian of U, and I and X denote the intermediate disks and the payload. By Haynsworth's inertia additivity{{haynsworth1968}}, the number of unstable directions of the whole arm with the payload held equals the sum over the clamped segments plus that of **H**~II~. The arm's shape is therefore stable exactly when every segment is clamped-stable and **H**~II~ is positive definite. We use λ~min~(**H**~II~) as the stability margin, which falls to zero at a fold{{maddocks1987,till2017}}. Separately, a payload left free under fixed tensions obeys **M**δ$\ddot{\mathbf{X}}$ + **K**~X~δ**X** = 0 and is open-loop stable only if **K**~X~ is positive definite. The tensions thus set both where the payload is pushed and how stiffly it is held, as with antagonistic muscles{{hogan1984}}.

## Tensions and the inverse map

The inverse map asks which tensions give a wrench **w** at pose **X**. With 3n loads and 2n tensions as unknowns and 3n + 3 equations, 2n − 3 directions are spare co-contractions. Writing each pair with one difference D~k~ removes n of them. With fixed totals{{bendale2026a}}, T~k~^±^ = (C~k~ ± D~k~)/2. With minimal co-contraction, used for every result here, the slack side keeps T~min~ and the pulling side carries the difference,

$$T_k^{\pm} = T_{\min} + \tfrac{1}{2}\left(\sqrt{D_k^{2}+\varepsilon^{2}} \pm D_k\right), \qquad (8)$$

smoothed at D~k~ = 0 by ε = 0.05, with no upper limit. For n = 3 this leaves 12 equations in the 12 unknowns (**L**, **D**), solved by Newton's method. When only the payload position is prescribed (free orientation), the angle equation is dropped and the solutions form a one-parameter family. We take the member that minimises ½Σ(D~k~/s~k~)², moving along the Jacobian's null vector against the gradient and restoring the equations by minimum-norm Newton steps{{liegeois1977}}. Four iterations run per control step, so the optimum is approached over successive steps. In this mode the moment demand is zero, because estimating the angular acceleration from past steps fed back into the chosen angle and diverged. In front of the base the arm can hold a payload bowed up or down. When the current solution is poor, the mirrored one is tried and taken if it needs 5% less tension, with a 0.3 s dwell, for |y| < 0.8 and x > 0 only.

## Payload dynamics and the plants

The payload obeys

$$\mathbf{M}\ddot{\mathbf{X}} = \mathbf{w}(\mathbf{X},\mathbf{T}) - \mathbf{c}\dot{\mathbf{X}} + \mathbf{w}_{\mathrm{ext}}, \qquad (9)$$

with **w** from the chain and **w**~ext~ the pushes, unknown to the controller. The damping belongs to the plant only. In the implicit model plant{{till2019}} the time derivatives are replaced by the BDF-α formula, $\dot{\mathbf{X}} = c_0\mathbf{X} + \mathbf{X}_h$ and $\ddot{\mathbf{X}} = c_0\dot{\mathbf{X}} + \mathbf{V}_h$, with c~0~ = (1.5 + α)/(Δt(1 + α)), history terms from the last two steps, α = −0.2 and Δt = 1 ms. Each step is then one Newton solve in the base loads, with equation (9) as the payload's boundary condition, an exact Jacobian and linearly extrapolated loads as the start. It takes 1.25 iterations on average and 3 at most. The payload rows contain c~0~²**M X** ≈ 10^5^, which must cancel, and a nearly straight segment makes the first full step overshoot there. The line search therefore measures those rows as a position error, scaled by 10³/(c~0~²**M** + c~0~**c**), a form of the cancellation problem described by Till and colleagues. The explicit reference integrates equation (9) by RK4 with five equilibrium solves per 1 ms step.

The SOFA beam plant{{faure2012}} models each segment with 160 corotational beam elements (EI = 1, EA = 10^4^), clamped at the base and constrained to the plane, and each tendon with a SoftRobots cable constraint in force mode, routed hole to hole{{coevoet2017}}. That force mode imposes an impulse, so a tension T is sent as T Δt; otherwise the cables act 1,000 times too strongly. The rod's total mass is 0.015, with Rayleigh mass damping 0.1 and Δt = 1 ms. Each run starts with the payload held by a stiff, heavily damped spring for 1.5 s while the arm settles to SOFA's own equilibrium. Under constant tensions SOFA converges to the chain model at first order in element size: the model's payload wrench at SOFA's settled pose falls from 0.039 at 20 elements per segment to 0.006 at 160. The Cosserat plant uses the SOFA Cosserat plugin (v25.12) with constant-strain sections{{renda2018,adagolodjo2021}} bending in the plane only, so the rod is exactly inextensible and unshearable like the elastica. It converges at the same order (wrench error 0.011, 0.006 and 0.003 at 10, 20 and 40 sections). Its mapped velocities disagreed with its positions, so the tip kinematics fed to the IMU are taken from positions.

## Controller

The feedforward solves the inverse map at **X**\* with **w**~ff~ = **M**$\ddot{\mathbf{X}}$\* (zero in quasi-static mode; force part only with free orientation). Equation (2) gives the feedback wrench with **K**~p~ = ω~n~², **K**~d~ = 2ζω~n~ and **K**~i~ = **K**~p~ω~i~ per axis. Write the inverse-map equations at the reference as **F**(**L**, **D**; **X**\*, **w**) = 0 with Jacobian **J** = ∂**F**/∂(**L**, **D**). A wrench change then needs **J**[δ**L**; δ**D**] = **b**, with **b** holding −**w**~fb~ in the wrench rows. We solve it with Tikhonov damping through the singular value decomposition **J** = Σσ~i~**u**~i~**v**~i~^T^,

$$\begin{bmatrix}\delta\mathbf{L}\\ \delta\mathbf{D}\end{bmatrix} = \sum_i \frac{\sigma_i}{\sigma_i^{2}+\mu^{2}}\left(\mathbf{u}_i^{\mathsf T}\mathbf{b}\right)\mathbf{v}_i,\qquad \mu = 10^{-6}\,\sigma_{\max}, \qquad (10)$$

and cap |δD~k~| ≤ ΔD~max~ = 2. For σ~i~ ≫ μ this is the exact inverse. With a condition number of about 7 × 10^4^, the smallest singular value is still about 14μ and its gain is cut by 0.5%, so the damping acts only near a fold. Per axis, with payload stiffness k~X~, the characteristic polynomial s³ + K~d~s² + (K~p~ + k~X~/m)s + K~i~ is stable (Routh–Hurwitz) when K~d~(K~p~ + k~X~/m) > K~i~ > 0. The default gains are ω~n~ = 5 rad s^−1^ in x and y and 15 rad s^−1^ in ψ, ζ = 1 and ω~i~ = 0.2ω~n~ (K~p~ = 25 s^−2^, K~d~ = 10 s^−1^, K~i~ = 25 s^−3^ in x and y), so the condition holds for k~X~ > −2.25. The integral wrench is clamped at ±0.5 per axis and stops accumulating while the tension correction is saturated. Control runs at 100 Hz, the plant and sensors at 1 kHz. A feedforward solution is accepted only if Newton converged within its budget, every T ≥ T~min~ and λ~min~(**H**~II~) > 0. Every tenth step, or every step once the margin is small, each segment's clamped stability is checked too. Trajectories start and stop with quintic timing, and a path follower picks its speed online from speed-up, coast and brake candidates. Live input is a velocity command with speed, acceleration and jerk limits, accepted only if the payload could also be held at rest there.

## State estimation

In the payload frame the accelerometer reads **f** = **R**(ψ)^T^$\ddot{\mathbf{p}}$ + **b**~a~ + **η**~a~ and the gyro ω = $\dot{\psi}$ + b~g~ + η~g~, at 1 kHz, with constant biases drawn once per run and white noise. Three grades use representative datasheet values: navigation (accelerometer noise 10 μg Hz^−1/2^ and bias 25 μg, gyro angle random walk 0.002° h^−1/2^ and bias 0.005° h^−1^), tactical (50 μg Hz^−1/2^, 300 μg, 0.1° h^−1/2^, 1° h^−1^) and consumer MEMS (150 μg Hz^−1/2^, 5 mg, 0.5° h^−1/2^, 20° h^−1^). They are converted to arm units with L = 0.2 m. Strapdown integration{{titterton2004}} is trapezoidal in angle, acceleration and velocity; holding each sample constant over the step left a velocity bias that drifted the position by 0.18 L in 14 s. The six tendon lengths are read with white noise of 10^−5^ L (2 μm at L = 0.2 m). The length fix linearises the model lengths about the estimate, with the inner disks following the payload,

$$\mathbf{J}_\lambda = \frac{\partial\boldsymbol{\lambda}}{\partial\mathbf{P}_I}\left(-\mathbf{H}_{II}^{-1}\mathbf{H}_{IX}\right) + \frac{\partial\boldsymbol{\lambda}}{\partial\mathbf{X}},\qquad \delta\mathbf{X} = \left(\mathbf{J}_\lambda^{\mathsf T}\mathbf{J}_\lambda\right)^{-1}\mathbf{J}_\lambda^{\mathsf T}\left(\boldsymbol{\lambda}_{\mathrm{meas}} - \boldsymbol{\lambda}(\hat{\mathbf{X}})\right), \qquad (11)$$

and blends δ**X** into the IMU estimate as $\hat{\mathbf{X}} \leftarrow \hat{\mathbf{X}} + 2\zeta\omega_c\Delta t\,\delta\mathbf{X}$ and $\hat{\mathbf{V}} \leftarrow \hat{\mathbf{V}} + \omega_c^{2}\Delta t\,\delta\mathbf{X}$, a second-order complementary filter{{higgins1975}} with ω~c~ = 3 rad s^−1^. With encoders only, the pose is predicted at constant velocity and corrected by an alpha–beta filter{{kalata1984}} of bandwidth 60 rad s^−1^. Below about 40 rad s^−1^ its lag destabilises the 15 rad s^−1^ angle loop, and above about 80 rad s^−1^ the filter itself is unstable at 100 Hz. With the IMU only, the model's predicted acceleration at the estimate is compared with the measured one, **ν** = **a**~meas~ − **M**^−1^(**w**($\hat{\mathbf{X}}$, **T**) − **c**$\hat{\mathbf{V}}$) ≈ **M**^−1^**K**~X~($\hat{\mathbf{X}}$ − **X**). A damped least-squares step then corrects the position with gain 0.05, at most 0.002 L per step, skipping mismatches above 2 so that a push does not corrupt the estimate. This model-aided navigation{{koifman1999}} cannot tell a steady unmodelled force from a position error.

## Web console and the runs

The console (console/server.py, standard-library Python with a static page) runs each simulation as a subprocess, `python -m bowstring.experiment <run_dir>`. The subprocess reads a flat configuration of every robot, model, controller, sensing and simulator parameter and writes the time series, arm frames and a summary. The robot (plant) and the controller's model can differ, which is how the mismatch runs were made. All report runs were submitted through the console's interface (POST /api/runs and /api/sweeps), eight at a time. Each is stored with its configuration under data/console/runs and can be replayed in the browser (Extended Data Fig. 1). The 87 runs were: 7 tasks with the baseline set-up; 3 sensing modes and 4 IMU-grade variants; 7 controller variants; 7 plant variants; and sweeps of lap time (8 values), robot stiffness B₁ with PID and with PD (9 each), robot payload mass with PID and with PD (7 each), push size with PID and with PD (6 each) and feedback bandwidth (7). Extended Data Table 2 lists every single run.

The position error is the distance from the plant's true payload position to the reference at the same instant, and the angle error likewise. The estimate bias is the distance from the true to the estimated position, and the control error that from the estimate to the reference. The controller time covers the feedforward, feedback and estimator correction in one 10 ms step. Runs used an Intel Core i7-12700 (20 threads) under Windows Subsystem for Linux 2, Python 3.12 with NumPy 2.5 and SciPy 1.18, SOFA 25.12 with SoftRobots and Cosserat v25.12, and C code compiled by GCC 16.

## Margins along the runs

For every stored frame (25 per second), the chain was re-solved at the true payload pose and the sent tensions, starting from loads balanced at the frame's disk poses, giving λ~min~(**H**~II~) and λ~min~(**K**~X~). Each segment was re-integrated to give its largest curvature |θ′|. A tendon's wrap angle is the sum of the turns between consecutive chords at the holes it passes, plus the turn from the base axis into its first chord. The capstan relation gives the tension at the anchor as T e^−μφ^ when the tendon slips towards the motor{{gao2017,kato2015}}.

## Sample design

The sample design has L = 0.2 m and two unidirectional carbon-fibre strips of width b = 10 mm with a 4 mm gap (T700 fibre, cyanate-ester matrix: E = 135 GPa, ρ = 1,550 kg m^−3^, fatigue strength σ~f~ about 1,000 MPa at 10^7^ cycles, expansion α = 0.3 × 10^−6^ K^−1^ along the fibres, conductivity k = 0.7 W m^−1^ K^−1^ through the thickness). The design curvature is κ~d~ = 1.25 × 4.09/L = 25.5 m^−1^ and the allowable strain amplitude ε~a~ = σ~f~/(1.5E). Then

$$h = \frac{2\varepsilon_a}{\kappa_d},\quad EI_0 = \frac{2Ebh^{3}}{12},\quad F_0 = \frac{EI_0}{L^{2}},\quad m_{\mathrm{eq}} = 0.1\,\frac{EI_0}{L^{3}}\,\mathrm{s}^{2},\quad m_{\mathrm{arm}} = 2\rho b h\,(3L). \qquad (12)$$

With the payload mass m~eq~ the simulated dynamics apply unchanged, in seconds; with a heavier payload m~p~ every time stretches by (m~p~/m~eq~)^1/2^. At fixed b, substituting h gives F~0~ ∝ Eε~a~³/κ~d~³. The first bending frequency of the arm without payload, clamped at the base, is f~1~ = (1.875²/2π)(EI₀/(μ(3L)^4^))^1/2^ with μ = 2ρbh. A face in sunlight absorbs q = 0.5 × 1,361 W m^−2^ (absorptance 0.5, bare); the through-thickness gradient bends the strip with curvature κ~th~ = αq/k{{gilmore2002}}, independent of h, and moves the tip by κ~th~(3L)²/2. Each tendon is two Kevlar 49 strands (E = 112 GPa, strength 3,000 MPa) of 0.3 mm diameter, a practical minimum for handling and wear, in rows at z~r~ = ±20 mm; each carries half the tension, and strength alone would need 0.04 mm at a safety factor of 3. Twisting disk j by α about the backbone moves a hole at ±z~r~ by ∓z~r~α along the disk normal **ν**~j~, so the two strands change length by ∓z~r~α(**u**·**ν**~j~), with **u** the chord direction. Both strands wind on one drum, which cannot take up the difference, so they resist the twist with stiffness 2(EA/λ~d~)z~r~²(**u**·**ν**~j~)² per tendon, λ~d~ being the drum-to-anchor length. With EA = 7.9 kN, λ~d~ = 0.6 m and a 60° segment bend (**u**·**ν**~j~ ≈ sin 30°), this is 2.6 N m rad^−1^, against 2Gbh³/(3L) = 0.01 N m rad^−1^ for the strips in torsion (G = 5 GPa). On the slack side of a pair, where each strand carries T~min~/2 ≈ 0.016 N, a twist of about 0.01° already slackens one strand, and the other then resists alone at half this stiffness. In a straight segment **u**·**ν**~j~ = 0, and only the strips and the strands' sideways pull resist. The catching estimate takes an object as heavy as the catcher moving at v = 0.26 m s^−1^, braked by a constant force F~0~: time 2m~eq~v/F~0~ and distance vt/2. The pose error from an uncertain tendon stiffness uses a mean tendon length of 2L and the scan's sensitivity of about 5 L of pose per L of tendon length. Properties are representative handbook and datasheet values, not qualified allowables. Physical values of the console results are the non-dimensional ones times L for lengths and EI₀/L² for forces.

## Statistics and reproducibility

The simulations are deterministic. IMU and encoder noise come from fixed seeds, so each set-up was run once and no confidence intervals are given. Variation across noise realisations, manufacturing tolerances and parameter uncertainty was not sampled. The workspace and stability maps come from a deterministic grid scan of 64,000 tension sets.

To reproduce the results, install the environment (environment.yml), check the compiled code and the real-time solver with `python tests/test_realtime.py`, start the console with `bash console/run.sh` and submit the run matrix with `python report/src/submit_runs.py` (it stores the run identifiers in report/src/manifest.json). Then `report/src/margins.py` and `report/src/sample_design.py` compute the margins and the sample design, `report/src/fig1.py` to `fig10.py` draw the figures, and `report/build/build_docx.py` builds this document. The SOFA runs need the separate SOFA environment described in the repository.

## Data availability

The run outputs (configurations, time series and arm frames of all 87 console runs, about 165 MB) and the scan files behind Fig. 3 are regenerable with the code and are available from the corresponding author.

## Code availability

The model, controller, console, figure scripts and this document's build are at https://github.com/grraxx/bowstring_arm{{bendale2026code}}.

# Discussion

An exact model of the bowstring arm is fast and well conditioned enough to invert online at 100 Hz. Tension alone cannot hold a payload in front of the arm, but feedback that never leaves the feedforward's equilibrium branch tracks to about 10^−3^ segment lengths on the model plant and 3 × 10^−3^ on an independent finite-element plant.

These results are from simulation only. The model plant shares the controller's model. The SOFA plants have independent mechanics but the same idealised tendons: inextensible, frictionless and with thin disks. The massless-arm assumption held on SOFA at a rod-to-payload mass ratio of 0.15 with encoders and IMU, but not with encoders alone, because the disks vibrate and the encoder fix reads the vibration as payload motion. The motion is planar (the second tendon row and the roll joint of Fig. 9 are proposals, not simulated), the inverse map is square only for three segments, the stability argument of equation (3) freezes **K**~X~ and assumes perfect state, and each set-up was run once with fixed noise seeds. We accepted these limits because the first question was whether exact mechanics and online control are compatible at all. Supplementary Table 1 lists each design choice, the alternatives weighed and why each was not taken further.

**More segments.** More segments add reach and alternating bends along the arm (Fig. 10a), which threading through a cluttered bay needs. One chain evaluation grows only from about 60 μs for three segments to about 105 μs for six (Fig. 10b). The real change is that the inverse map gains n − 3 spare directions: co-contractions that keep the payload wrench but change the arm's shape and stiffness. They can be resolved by the reduced-gradient method already used here for the free payload angle{{liegeois1977}}, with an objective that weighs tension, payload stiffness, stability margin and clearance from obstacles. With four or more segments this allows whole-arm shape control, keeping the intermediate disks away from equipment.

**A more robust, space-ready controller.** The results point to four steps. First, estimate segment stiffness online, since a 10% error in B₁ or B₂ costs more than any other model error{{slotine1991}}, or give the estimate an absolute fix, such as a camera on the servicer viewing a fiducial on the payload. Second, replace hand-tuned gains and fallbacks with a gain-scheduled or model-predictive law that respects tension and stability limits explicitly{{rawlings2017,zhou1998}}, and prove stability with the estimator in the loop, for example by contraction analysis{{lohmiller1998}}. Third, add the hardware effects the model omits: a friction-aware tension map, conditional integration triggered by push detection, and fault detection, isolation and recovery for a slack, broken or stuck tendon, assessed by failure-mode, effects and criticality analysis{{ecss_fmeca}}. Fourth, fit the computation to flight processors, which are one to two orders of magnitude slower than a desktop core{{lentaris2018}}, so the 1.1 ms mean step would no longer fit in 10 ms. The options are lower control rates (the payload's bandwidth is only 5–15 rad s^−1^), precomputed segment tables, fixed-iteration solvers and programmable-logic acceleration.

**Sample design.** The carbon-fibre and Kevlar arm of Table 2 shows the physical scale: mean tracking errors below 0.6 mm for a 163 g payload, with tensions below 3 N. Its backbone strain and tendon loads leave margin, so for hardware the open items are friction at the holes, stiffness calibration and the space environment, not strength. With a roll joint (Fig. 9) the same arm covers a solid of revolution; catching drifting objects, which needs a prediction of the object's path and a planner for the meeting point, is the next case to simulate.

![**Fig. 10 | More segments.** **a**, Rest shapes from the chain model for three, four and five segments of the same total length (drawn at scale 3/n). Light, a plain curl (last pair only). Dark, with tendons: alternating pulls give an S-shape, with more inflections for more segments (tension differences (1.0, −1.5, 2.0), (2.5, −3.5, 3.0, −1.0) and (1.5, −2.5, 2.5, −2.0, 0.8) EI₀/L²). The inverse map has 3n + 3 equations and 4n unknowns, so n − 3 spare directions. **b**, Time for one chain evaluation (compiled, one core) against the number of segments.](figures/fig10_segments.png){width=100%}

# References

{{REFERENCES}}

# Acknowledgements

[To be completed.]

# Author contributions

G.B. conceived the arm, developed the model, controller and console, ran the simulations and wrote the paper.

# Competing interests

The author declares no competing interests.
