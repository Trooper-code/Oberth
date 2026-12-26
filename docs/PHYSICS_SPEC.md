# Physics & Simulation Specification — `<PROJECT_NAME>`

> **Status:** Foundational Specification v1.0  
> **Numeric Precision:** IEEE-754 `f64` (`double`) everywhere; strict deterministic mode (`-fno-fast-math`, deterministic PRNG seeds)  
> **Unit System:** Strict SI (`m`, `kg`, `s`, `rad`, `N`, `Pa`, `K`, `J`, `W`, `mol`)

This document specifies the exact mathematical models, numerical integrators, failure criteria, sensor noise models, and procedural star-system stability rules implemented in the C++20/23 headless physics core (`libsimcore`).

---

## 1. Physical Constants & Reference Values

All subsystems use identical compile-time `constexpr double` constants:

| Symbol | Constant | Value | Units |
| :--- | :--- | :--- | :--- |
| $G$ | Newtonian gravitational constant | `6.67430e-11` | $\text{m}^3\,\text{kg}^{-1}\,\text{s}^{-2}$ |
| $g_0$ | Standard gravity (for $I_{sp}$ definition) | `9.80665` | $\text{m}\,\text{s}^{-2}$ |
| $c$ | Speed of light in vacuum | `299792458.0` | $\text{m}\,\text{s}^{-1}$ |
| $R_u$ | Universal gas constant | `8.314462618` | $\text{J}\,\text{mol}^{-1}\,\text{K}^{-1}$ |
| $\sigma_{SB}$ | Stefan–Boltzmann constant | `5.670374419e-8` | $\text{W}\,\text{m}^{-2}\,\text{K}^{-4}$ |
| $\text{AU}$ | Astronomical unit | `149597870700.0` | $\text{m}$ |

---

## 2. Coordinate Systems & Precision Management

### 2.1 Primary Inertial Frame (ICRF-Aligned Barycentric)
All celestial body states are stored in a right-handed inertial Cartesian frame centered at the star system's initial barycenter $(X, Y, Z)$, with simulation epoch $t = 0.0\text{ s}$ (for Full-Scale Sol: J2000.0 TDB, `JD 2451545.0`).

### 2.2 Split-Coordinate / Dominant-Body Floating Origin
At outer-system or wide-binary scales (e.g., $1{,}000\text{ AU} \approx 1.5 \times 10^{14}\text{ m}$), a raw `f64` position has a 1-ULP quantization step of $\sim 3.3\text{ cm}$, which causes jitter during surface contact, landing gear compression, and low-altitude radar altimetry.

To eliminate quantization loss at arbitrary system scales, every **vessel state** is stored in **Anchor-Relative Split Coordinates**:

$$\mathbf{r}_{\text{bary}} = \mathbf{r}_{\text{anchor}}(t) + \Delta\mathbf{r}$$

$$\mathbf{v}_{\text{bary}} = \mathbf{v}_{\text{anchor}}(t) + \Delta\mathbf{v}$$

- `anchor_body_id`: The dominant gravitational body (or binary barycenter) nearest the vessel.
- $\Delta\mathbf{r}, \Delta\mathbf{v} \in \mathbb{R}^3$ (`f64`): Vessel position and velocity relative to the anchor body's center of mass.
- **Anchor Handoff Rule:** Whenever another body's gravitational acceleration exceeds $1.25\times$ the current anchor's acceleration (hysteresis band prevents rapid oscillation at Hill-sphere boundaries), the vessel seamlessly rebases:
  $$\Delta\mathbf{r}_{\text{new}} = \Delta\mathbf{r}_{\text{old}} + (\mathbf{r}_{\text{old\_anchor}} - \mathbf{r}_{\text{new\_anchor}})$$
  with exact velocity rebase and zero change to the physical barycentric trajectory.
- **Precision Guarantee:** Near any planetary surface ($\|\Delta\mathbf{r}\| \sim 10^7\text{ m}$), position resolution is better than $2 \times 10^{-9}\text{ m}$ (nanometers), even if the planet orbits a companion star $10{,}000\text{ AU}$ from the system barycenter.

### 2.3 Body-Fixed Equatorial Frame & Attitude
Each celestial body $i$ rotates at constant angular rate $\omega_i$ about its spin axis $\hat{\mathbf{s}}_i$ (defined by right ascension $\alpha_{0,i}$, declination $\delta_{0,i}$, and prime meridian angle $W_{0,i}$ at $t = 0$). The inertial-to-body-fixed rotation matrix $\mathbf{R}_{I \to B,i}(t)$ maps inertial position offsets into planetocentric latitude/longitude/altitude and computes local atmospheric co-rotation velocity:

$$\mathbf{v}_{\text{atm}}(\mathbf{r}) = \mathbf{v}_i + (\omega_i \hat{\mathbf{s}}_i) \times (\mathbf{r} - \mathbf{r}_i)$$

Vessel rigid-body orientation is represented by a unit quaternion $\mathbf{q}_{B \to I} = [w, x, y, z]$ (Hamilton convention, $\|\mathbf{q}\| = 1$) and body-frame angular velocity $\boldsymbol{\omega}_B = [\omega_x, \omega_y, \omega_z]^T\text{ rad/s}$.

---

## 3. Gravity & Orbital Mechanics

### 3.1 N-Body Gravitational Acceleration + $J_2$ Perturbation
For any celestial body $i$ of mass $m_i$ ($\mu_i = G m_i$), the mutual N-body gravitational acceleration is:

$$\mathbf{a}_i = \sum_{j \neq i} \mu_j \frac{\mathbf{r}_j - \mathbf{r}_i}{\|\mathbf{r}_j - \mathbf{r}_i\|^3}$$

For any vessel at barycentric position $\mathbf{r}$, the total gravitational acceleration is the sum of point-mass attractions from all bodies plus the zonal harmonic $J_2$ oblateness perturbation from any body $i$ within $r_{\text{rel}} < 25 R_{\text{eq},i}$ (where $J_{2,i} \neq 0$):

$$\mathbf{a}_{\text{grav}}(\mathbf{r}) = \sum_{i=1}^{N} \left( -\mu_i \frac{\mathbf{d}_i}{\|\mathbf{d}_i\|^3} + \mathbf{R}_{B \to I,i}(t)\,\mathbf{a}_{J_2,i}(\mathbf{d}_{B,i}) \right)$$

where $\mathbf{d}_i = \mathbf{r} - \mathbf{r}_i$, $\mathbf{d}_{B,i} = \mathbf{R}_{I \to B,i}(t)\mathbf{d}_i = [x_b, y_b, z_b]^T$, $r = \|\mathbf{d}_{B,i}\|$, and the body-fixed $J_2$ acceleration is:

$$\mathbf{a}_{J_2,i} = -\frac{3}{2} J_{2,i} \mu_i \frac{R_{\text{eq},i}^2}{r^5} \begin{bmatrix} x_b \left(1 - 5 \frac{z_b^2}{r^2}\right) \\ y_b \left(1 - 5 \frac{z_b^2}{r^2}\right) \\ z_b \left(3 - 5 \frac{z_b^2}{r^2}\right) \end{bmatrix}$$

### 3.2 Integrator Architecture & Adaptive Sub-Stepping

Because celestial mechanics requires long-term energy conservation while powered atmospheric ascent involves stiff non-conservative forces (thrust, drag, mass flow, ablation), the core uses a **dual-regime integrator**:

#### A. Celestial Body Propagator — 4th-Order Yoshida Symplectic Integrator
All $N$ celestial bodies advance on a global macro-step $\Delta t_c$ using the time-reversible 4th-order Yoshida composition of Velocity Verlet (Leapfrog) sub-steps:

$$w_1 = \frac{1}{2 - 2^{1/3}} \approx 1.3512071919596578, \qquad w_0 = -\frac{2^{1/3}}{2 - 2^{1/3}} \approx -1.7024143839193153$$

$$c_1 = c_4 = \frac{w_1}{2}, \quad c_2 = c_3 = \frac{w_0 + w_1}{2}, \quad d_1 = d_3 = w_1, \quad d_2 = w_0, \quad d_4 = 0$$

For each step $k = 1 \dots 4$:
1. Drift positions: $\mathbf{r}_i \leftarrow \mathbf{r}_i + c_k \Delta t_c \mathbf{v}_i$
2. Compute pairwise $\mathbf{a}_i(\mathbf{r})$ and kick velocities (for $k \le 3$): $\mathbf{v}_i \leftarrow \mathbf{v}_i + d_k \Delta t_c \mathbf{a}_i$

**Macro-Step Selection:**
$$\Delta t_c = \min\left(60.0\text{ s},\; \frac{T_{\text{min}}}{2000}\right)$$
where $T_{\text{min}}$ is the shortest orbital period of any bound pair in the system (including close moons or tight binary stars). Over 100 simulated years, total system energy drift remains $|\Delta E / E_0| < 10^{-11}$.

During vessel sub-steps inside $[t_n, t_n + \Delta t_c]$, celestial body positions and velocities are evaluated via **cubic Hermite interpolation** using the endpoint states $(\mathbf{r}_n, \mathbf{v}_n)$ and $(\mathbf{r}_{n+1}, \mathbf{v}_{n+1})$, ensuring $C^1$ continuity and $\mathcal{O}(\Delta t_c^4)$ accuracy without recomputing N-body mutual forces.

#### B. Vessel Propagator — Regime-Adaptive Symplectic / RK4
Each vessel operates in one of two numerical regimes automatically selected per tick:

| Vessel Regime | Trigger Condition | Integrator | Timestep $\Delta t_v$ |
| :--- | :--- | :--- | :--- |
| **Ballistic Vacuum Coast** | Thrust $= 0$, $h > h_{\text{atm}}$, no surface contact, flight computer in sleep/coast mode | **Velocity Verlet** (symplectic) | $\Delta t_v = \text{clamp}\left(\eta \min_i \sqrt{\frac{\|\mathbf{d}_i\|^3}{\mu_i}},\; 0.05\text{ s},\; \Delta t_c\right)$, $\eta = 2 \times 10^{-3}$ |
| **Active / Atmospheric / Contact** | Engine firing, RCS active, $h \le h_{\text{atm}}$, surface contact, or flight computer active at $f_{\text{fc}} \in [50, 100]\text{ Hz}$ | **Classic 4th-Order Runge-Kutta (RK4)** integrating $[\Delta\mathbf{r}, \Delta\mathbf{v}, \mathbf{q}, \boldsymbol{\omega}_B, m_{\text{prop}}, m_{\text{abl}}]$ | Control tick $\Delta t_{\text{fc}} = 1/f_{\text{fc}}$ (`0.01 s` or `0.02 s`), subdivided into $N_{\text{sub}} \in [1, 16]$ substeps whenever $\|\mathbf{a}\| \Delta t_{\text{sub}} > 5\text{ m/s}$ or $q > 20\text{ kPa}$ or ground contact active |

Rigid-body rotational kinematics integrate quaternion derivative $\dot{\mathbf{q}} = \frac{1}{2}\mathbf{q} \otimes [0, \boldsymbol{\omega}_B]$ (renormalized every step) and Euler's equation:

$$\mathbf{I}_B \dot{\boldsymbol{\omega}}_B + \boldsymbol{\omega}_B \times (\mathbf{I}_B \boldsymbol{\omega}_B) = \boldsymbol{\tau}_{\text{eng}} + \boldsymbol{\tau}_{\text{rcs}} + \boldsymbol{\tau}_{\text{aero}} + \boldsymbol{\tau}_{\text{contact}}$$

where the inertia tensor $\mathbf{I}_B(t)$ and center of mass $\mathbf{x}_{CM}(t)$ are recomputed analytically from current tank fill fractions and remaining stages.

---

## 4. Parametric Propulsion & Structural Mass Model

No engine or tank has hardcoded "game stats." Performance and dry mass are derived directly from schematic parameters using first-principles rocketry equations.

### 4.1 Propellant Chemistry Presets

| Preset ID | Propellants (Fuel / Ox) | Stoich / Design O/F | Chamber Temp $T_c$ (K) | Exhaust $\gamma$ | Exhaust Molar Mass $M_e$ (g/mol) | Fuel / Ox Density (kg/m³) | Char. Velocity $c^*$ (m/s) | Ignition Limit |
| :--- | :--- | :---: | :---: | :---: | :---: | :---: | :---: | :--- |
| `RP1_LOX` | Kerosene / Liquid $\text{O}_2$ | `2.56` | `3670` | `1.24` | `23.3` | `810` / `1141` | `1790` | Finite (TEA-TEB igniter, default `3`) |
| `CH4_LOX` | Liquid $\text{CH}_4$ / $\text{O}_2$ | `3.60` | `3550` | `1.22` | `20.5` | `422` / `1141` | `1860` | Spark/torch (unlimited) |
| `LH2_LOX` | Liquid $\text{H}_2$ / $\text{O}_2$ | `6.00` | `3450` | `1.21` | `13.8` | `71` / `1141` | `2320` | Spark/torch (unlimited) |
| `UDMH_NTO` | UDMH / $\text{N}_2\text{O}_4$ | `2.60` | `3400` | `1.25` | `22.8` | `791` / `1442` | `1720` | Hypergolic (unlimited) |
| `MONOPROP_N2H4` | Hydrazine (Catalytic) | `N/A` | `1350` | `1.30` | `16.0` | `1004` / `—` | `1310` | Catalyst bed (unlimited) |

### 4.2 Isentropic Nozzle & Backpressure Equations
An engine node specifies: propellant preset, chamber pressure $p_c$ (Pa), throat area $A_t$ ($\text{m}^2$), nozzle expansion ratio $\epsilon = A_e / A_t$, combustion efficiency $\eta_{c^*} \in [0.92, 0.99]$ (default `0.97`), nozzle efficiency $\eta_{cf} \in [0.94, 0.99]$ (default `0.97`), minimum throttle $u_{\min} \in [0.1, 1.0]$, and gimbal range $\theta_{\text{gimbal}}$.

1. **Mass Flow Rate** (at throttle $u \in [u_{\min}, 1.0]$, scaling chamber pressure $p_{c,\text{eff}} = u \cdot p_c$):
   $$\dot{m} = \frac{p_{c,\text{eff}}\, A_t}{\eta_{c^*} c^*}$$

2. **Supersonic Exit Mach Number $M_e > 1$:** Solved once at schematic validation via Newton–Raphson on the isentropic area-Mach relation:
   $$\epsilon = \frac{A_e}{A_t} = \frac{1}{M_e} \left[ \frac{2}{\gamma + 1} \left(1 + \frac{\gamma - 1}{2} M_e^2\right) \right]^{\frac{\gamma + 1}{2(\gamma - 1)}}$$

3. **Nozzle Exit Pressure & Velocity:**
   $$p_e = p_{c,\text{eff}} \left(1 + \frac{\gamma - 1}{2} M_e^2\right)^{-\frac{\gamma}{\gamma - 1}}$$
   $$v_e = \eta_{cf} \sqrt{\frac{2 \gamma}{\gamma - 1} \frac{R_u T_c}{M_e} \left[ 1 - \left(\frac{p_e}{p_{c,\text{eff}}}\right)^{\frac{\gamma - 1}{\gamma}} \right]}$$

4. **Net Thrust & Ambient-Degraded $I_{sp}$** at local atmospheric pressure $p_a(h)$:
   $$F(p_a) = \dot{m}\, v_e + (p_e - p_a)\, A_e$$
   $$I_{sp}(p_a) = \frac{F(p_a)}{\dot{m}\, g_0}$$

5. **Summerfield Flow-Separation Failure Criterion:**
   Operating a high-expansion vacuum nozzle deep in an atmosphere causes boundary-layer shock separation and destructive asymmetric side loads:
   - **Warning Zone ($0.25 \le p_e / p_a < 0.35$):** Thrust degrades by an additional 15%, random lateral disturbance torque $\tau_{\text{sep}} \sim \mathcal{N}(0, (0.04 F L_{\text{noz}})^2)$ is injected, and telemetry raises `FLAG_FLOW_SEPARATION_WARN`.
   - **Catastrophic Failure ($p_e / p_a < 0.25$ while firing for $> 0.25\text{ s}$):** Nozzle structural rupture (`FAIL_NOZZLE_FLOW_SEPARATION`), zeroing thrust and imparting an impulse torque.

### 4.3 Parametric Dry-Mass Scaling
To force authentic mass-fraction optimization:

- **Propellant Tank Dry Mass:** Cylindrical shell (radius $R$, length $L_{\text{cyl}}$) with 2:1 ellipsoidal domes, material alloy (`AL_LI_2195`, `STEEL_304L`, `CARBON_COMP`), operating ullage pressure $p_{\text{tank}}$, safety factor $SF = 1.4$:
  $$t_{\text{wall}} = \max\!\left(t_{\min},\; \frac{p_{\text{tank}}\, R \cdot SF}{\sigma_y}\right), \qquad m_{\text{tank}} = \rho_{\text{mat}}\, A_{\text{surface}}\, t_{\text{wall}} \cdot k_{\text{weld}} + m_{\text{insul}}$$
  where $k_{\text{weld}} = 1.18$ accounts for baffles, weld lands, and slosh rings, and $m_{\text{insul}} = \rho_{\text{insul}} A_{\text{surface}}$ applies to cryogenic propellants (`LOX`, `LCH4`, `LH2`).
- **Engine Dry Mass:** Scales with vacuum thrust $F_{\text{vac}}$, chamber pressure $p_c$ (heavier turbopumps/wall thickness), and nozzle area $A_e$:
  $$m_{\text{eng}} = k_0 + k_F \left(\frac{F_{\text{vac}}}{10^5\text{ N}}\right)^{0.85} \left(\frac{p_c}{10^7\text{ Pa}}\right)^{0.22} + k_A\, A_e$$
  with baseline calibrated coefficients ($k_0 = 18\text{ kg}$, $k_F = 115\text{ kg}$, $k_A = 42\text{ kg/m}^2$), yielding realistic engine TWRs of $\sim 60\text{–}130$ depending on chamber pressure and expansion ratio.

---

## 5. Atmospheric, Aerodynamic & Thermal Models

### 5.1 Layered Hydrostatic Atmosphere
Each atmospheric body is defined by gas molar mass $M$ ($\text{kg/mol}$), adiabatic index $\gamma$, surface reference pressure $P_0$ (Pa), surface temperature $T_0$ (K), and an ordered list of $K$ altitude layers $[h_k, h_{k+1})$ with constant temperature lapse rate $L_k = dT/dh$ ($\text{K/m}$), up to an exosphere cutoff $h_{\max}$ where $\rho < 10^{-12}\text{ kg/m}^3$.

Using geopotential-adjusted local gravity $g(h) = \mu / (R + h)^2$ (evaluated at layer midpoint $g_k$ for analytical continuity):
- **Isothermal layer ($|L_k| < 10^{-9}\text{ K/m}$):**
  $$T(h) = T_k, \qquad H_k = \frac{R_u T_k}{M g_k}, \qquad P(h) = P_k \exp\!\left(-\frac{h - h_k}{H_k}\right)$$
- **Gradient layer ($L_k \neq 0$):**
  $$T(h) = T_k + L_k (h - h_k), \qquad P(h) = P_k \left(\frac{T(h)}{T_k}\right)^{-\frac{M g_k}{R_u L_k}}$$
- **Density & Speed of Sound:**
  $$\rho(h) = \frac{P(h) M}{R_u T(h)}, \qquad a(h) = \sqrt{\gamma \frac{R_u}{M} T(h)}$$

### 5.2 Multi-Regime Aerodynamics
The schematic validator computes aggregate outer-mold-line (OML) parameters for each active stage configuration: reference cross-sectional area $A_{\text{ref}} = \pi D_{\max}^2 / 4$, total length $L$, fineness ratio $\lambda = L / D_{\max}$, nose half-angle $\theta_n$ (or blunt heat-shield nose radius $R_n$), lifting/fin planform area $S_{\text{fin}}$, and estimated axial center of pressure $x_{CP}(M)$.

Given air-relative velocity $\mathbf{v}_{\text{rel}} = \mathbf{v}_{\text{bary}} - \mathbf{v}_{\text{atm}}$, dynamic pressure $q = \frac{1}{2}\rho \|\mathbf{v}_{\text{rel}}\|^2$, Mach number $M = \|\mathbf{v}_{\text{rel}}\| / a$, and angle of attack $\alpha$:

- **Zero-Lift Drag Coefficient $C_{D0}(M)$:** Smooth $C^1$-blended piecewise model across four regimes:
  1. **Subsonic ($M < 0.8$):** Skin friction + base drag, $C_{D0,\text{sub}} = 0.08 + \frac{0.25}{\lambda} + C_{D,\text{blunt}}$ (where blunt capsule shields have $C_{D,\text{blunt}} \approx 0.9\text{–}1.3$).
  2. **Transonic Drag Rise ($0.8 \le M \le 1.25$):** Smooth Hermite bell peaking at $M \approx 1.05$ with $\Delta C_{D,\text{wave}} = 0.35 + \frac{0.45}{\lambda^{0.7}}$.
  3. **Supersonic ($1.25 < M \le 5.0$):** Prandtl-Glauert / wave-drag decay proportional to $1 / \sqrt{M^2 - 1}$ transitioning toward slender-cone/blunt-body asymptote.
  4. **Hypersonic ($M > 5.0$):** Modified Newtonian impact limit $C_{D0,\text{hyp}} \to C_{p,\max}\sin^2\theta_{\text{eff}}$ (approaching $\sim 1.4\text{–}1.7$ for blunt capsules, $\sim 0.25\text{–}0.40$ for slender fairings).
- **Lift & Induced Drag:**
  $$C_L(M, \alpha) = C_{L\alpha}(M) \sin(2\alpha)/2 + C_{N,\text{cross}}\sin^2\alpha \cos\alpha$$
  $$C_D(M, \alpha) = C_{D0}(M) + k_i C_L^2 + C_{D,\text{cross}}|\sin^3\alpha|$$
- **Aerodynamic Stability Torque:**
  $$\boldsymbol{\tau}_{\text{aero}} = (\mathbf{x}_{CP}(M) - \mathbf{x}_{CM}(t)) \times \mathbf{F}_{\text{aero},B}$$
  If $x_{CP}$ sits ahead of $x_{CM}$ without sufficient gimbal/fin authority, the rocket pitches uncontrollably and breaks apart under lateral loads.
- **Structural Load Failure:**
  Every structural node carries a maximum dynamic pressure $q_{\max}$ (default `65 kPa` for typical launchers) and lateral bending load limit $(q \cdot |\alpha|)_{\max}$ (default `5.5 kPa·rad`). Exceeding either for $> 0.1\text{ s}$ triggers `FAIL_AERO_STRUCTURAL_BREAKUP`.

### 5.3 Reentry Heating & Ablative Heat-Shield Depletion
For any exposed nosecone, fairing, or heat-shield node facing the velocity vector ($\cos\alpha_{\text{face}} > 0$):

1. **Convective Stagnation Heat Flux (Sutton–Graves):**
   $$\dot{q}_{\text{conv}} = k_{SG} \sqrt{\frac{\rho}{R_n}}\, v_{\text{rel}}^3 \quad [\text{W/m}^2]$$
   Chemistry-dependent Sutton–Graves coefficients $k_{SG}$ ($\text{kg}^{1/2}\,\text{m}^{-1}$):
   - $\text{N}_2/\text{O}_2$ (Earth/Titan-like): `1.7415e-4`
   - $\text{CO}_2$-dominated (Mars/Venus-like): `1.896e-4`
   - $\text{H}_2/\text{He}$ (Gas giants): `1.10e-4`
   - General procedural mix: interpolated by dominant molecular species in planet config.

2. **Radiative Stagnation Heat Flux (High-Speed Entry, $v_{\text{rel}} > 6{,}500\text{ m/s}$):**
   Simplified Tauber–Sutton correlation:
   $$\dot{q}_{\text{rad}} = C_{\text{rad}} R_n^{a_r} \rho^{1.22} f(v_{\text{rel}})$$
   where $f(v)$ ramps smoothly from $0$ at $6.5\text{ km/s}$ to full radiative shock contribution above $9.5\text{ km/s}$.

3. **Thermal Balance & Ablation:**
   Surface temperature $T_w$ evolves via lumped thermal capacitance $C_{\text{th}} \dot{T}_w = \dot{q}_{\text{conv}} + \dot{q}_{\text{rad}} - \epsilon_{\text{em}} \sigma_{SB} T_w^4 - \dot{q}_{\text{abl}}$:
   - While $T_w < T_{\text{abl}}$ (ablation onset, e.g., `1900 K` for PICA-like phenolic ablator): no mass loss, pure radiative + sensible heating.
   - Once $T_w \ge T_{\text{abl}}$: excess heat is absorbed by pyrolysis/ablation with effective heat of ablation $Q^*$ (e.g., `1.8e7 J/kg` for PICA, `1.2e7 J/kg` for Avcoat):
     $$\dot{m}_{\text{abl}} = A_{\text{shield}} \frac{\max(0,\; \dot{q}_{\text{conv}} + \dot{q}_{\text{rad}} - \epsilon_{\text{em}}\sigma_{SB} T_{\text{abl}}^4)}{Q^*}$$
   - **Burn-Through Failure:** If ablator mass reaches $0$ while $\dot{q}_{\text{net}}$ drives structural substrate temperature $T_{\text{sub}} > T_{\text{fail}}$ (e.g., `800 K` for Al-Li), the vehicle suffers `FAIL_THERMAL_BURNTHROUGH`.

---

## 6. Sensor Noise, Comms Blackout & Failure Models

All sensor noise is generated from a deterministic per-vessel `xoshiro256**` PRNG stream seeded from `(campaign_seed, mission_id, sensor_id)`.

### 6.1 Inertial Measurement Unit (IMU)
At each flight computer tick $\Delta t$:
- **3-Axis Gyroscope:**
  $$\tilde{\boldsymbol{\omega}} = (\mathbf{I} + \mathbf{S}_g)\boldsymbol{\omega}_B + \mathbf{b}_g(t) + \boldsymbol{\eta}_g, \qquad \boldsymbol{\eta}_g \sim \mathcal{N}\!\left(\mathbf{0}, \frac{\sigma_{\text{ARW}}^2}{\Delta t}\mathbf{I}\right)$$
  with first-order Gauss–Markov bias drift:
  $$\mathbf{b}_g(t + \Delta t) = e^{-\Delta t / \tau_g}\mathbf{b}_g(t) + \sigma_{b,g}\sqrt{1 - e^{-2\Delta t / \tau_g}}\,\mathbf{z}_g$$
- **3-Axis Accelerometer:** Identical structure measuring specific force $\mathbf{f}_B = \mathbf{R}_{I \to B}(\mathbf{a}_{\text{non-grav}})$ (gravity is **not** measured by an accelerometer—agents must propagate gravity using their own `WorldModel` or rely on external fixes!).
- **Typical Grade Defaults (Tactical MEMS / Ring-Laser):**
  - Low-cost sounding grade: $\sigma_{\text{ARW}} = 2 \times 10^{-4}\text{ rad}/\sqrt{\text{s}}$, $\sigma_{b,g} = 5 \times 10^{-5}\text{ rad/s}$, $\sigma_{\text{VRW}} = 3 \times 10^{-3}\text{ m/s}^{3/2}$.
  - Deep-space navigation grade (higher mass & cost): $10\times$ lower noise and bias instability.

### 6.2 Star Tracker
- Outputs noisy inertial attitude quaternion $\tilde{\mathbf{q}} = \mathbf{q}_{B \to I} \otimes \delta\mathbf{q}(\boldsymbol{\theta}_{\text{err}})$, with $\boldsymbol{\theta}_{\text{err}} \sim \mathcal{N}(\mathbf{0}, \sigma_{\text{st}}^2 \mathbf{I})$, default $\sigma_{\text{st}} = 50\text{ arcsec}$ ($2.42 \times 10^{-4}\text{ rad}$), update rate `2 Hz`.
- **Availability Failures:** Returns `STATUS_BLINDED` if the boresight points within $25^\circ$ of any star, within $15^\circ$ of an illuminated planetary limb, if atmospheric pressure $P(h) > 10\text{ Pa}$ (daylight sky scatter), or if $\|\boldsymbol{\omega}_B\| > 0.08\text{ rad/s}$ (slew smear).

### 6.3 Radar Altimeter & Barometer
- **Barometer:** Measures static pressure $\tilde{P} = P(h)(1 + \epsilon_{\text{scale}}) + \eta_P$, clamped to sensor floor (`0.1 Pa`). Saturates/corrupts at supersonic speeds unless calibrated by angle of attack (dynamic pressure leakage term $+0.02 q \sin^2\alpha$).
- **Radar Altimeter:** Valid only when slant altitude $h / \cos\theta_{\text{nadir}} \le h_{\text{radar\_max}}$ (default `25 km`) and nadir tilt $\theta_{\text{nadir}} < 35^\circ$. Noise $\sigma_h = 0.5\text{ m} + 0.002 h$.

### 6.4 Ground Optical Telescope (Tier 0 Discovery Sensor)
- Diffraction-limited angular resolution $\theta_{\text{res}} = 1.22 \lambda / D_{\text{tel}}$ ($\lambda = 550\text{ nm}$, default $D_{\text{tel}} = 0.6\text{ m}$ at Tier 0).
- Returns noisy Right Ascension / Declination ($\sigma_{\text{ang}} = \max(\theta_{\text{res}}, \theta_{\text{seeing}})$ where atmospheric seeing $\theta_{\text{seeing}} \approx 1.2\text{ arcsec}$), apparent angular diameter (only resolved when $\theta_{\text{body}} > 2\theta_{\text{res}}$), apparent bolometric magnitude, and optional radial velocity ($\sigma_{rv} = 5.0\text{ m/s}$).
- Blocked if target is below local horizon ($< 15^\circ$ elevation), within $12^\circ$ of a star, or during local daylight on atmospheric worlds (for faint targets).

### 6.5 Plasma Communications Blackout & Occultation
- **Line-of-Sight Occultation:** Ray from vessel to ground station (or relay satellite) is tested against all celestial body spheres $R_{\text{eq},i}$. Any intersection blocks RF transmission.
- **Reentry Plasma Blackout:** Occurs when shock-layer ionization proxy exceeds critical threshold:
  $$\Phi_{\text{plasma}} = \rho\, v_{\text{rel}}^3 > 1.2 \times 10^8\text{ W/m}^2 \quad \text{and} \quad v_{\text{rel}} > 3{,}000\text{ m/s}$$
  During blackout, all uplink commands and live downlink packets are dropped (onboard flight recorder continues logging to finite flash RAM for post-blackout burst downlink).

---

## 7. Procedural Star System Generator & Stability Rules

Procedural systems are generated deterministically from a 64-bit `system_seed` and an `archetype` selector, then validated by a hard multi-stage physics filter before the benchmark starts.

### 7.1 Supported Archetypes & Parameter Ranges

| Archetype | Star Configuration | Home World / Targets | Key Mathematical Challenge |
| :--- | :--- | :--- | :--- |
| `SUPER_EARTH_SINGLE` | 1 main-sequence star ($0.6\text{–}1.4\,M_\odot$) | Home planet $g_0 \in [13, 24]\text{ m/s}^2$, $R \in [7{,}500, 11{,}000]\text{ km}$, dense atmosphere ($P_0 \in [1.5, 4.5]\text{ bar}$) | Severe $\Delta v$ to orbit ($12\text{–}15\text{ km/s}$), extreme max-Q & reentry heating, multi-stage optimization |
| `BINARY_PLANET_HOME` | 1 star ($0.7\text{–}1.2\,M_\odot$) | Home + companion planet with mass ratio $m_2/m_1 \in [0.15, 0.85]$ orbiting an empty-space barycenter outside both surfaces | Non-Keplerian figure-8 / barycentric transfers, rotating reference frames, shifting launch windows |
| `CLOSE_BINARY_STARS` | 2 stars ($a_{\text{bin}} \in [0.08, 0.25]\text{ AU}$, $e_{\text{bin}} \le 0.3$) | Circumbinary (P-type) planetary system with $a_p > 1.3 a_c$ | Periodic gravitational & insolation perturbations, dual-star star-tracker blinding |
| `TIDALLY_LOCKED_RESONANT` | Red/orange dwarf ($0.25\text{–}0.65\,M_\odot$) | Tidally locked home world + 2–3 resonant neighboring worlds (e.g., 3:2, 2:1 Laplace chain) | Strong planet-planet perturbations, short synodic windows, extreme day/night atmospheric scale-height contrast |
| `ECCENTRIC_MOONS` | 1 star + gas giant host ($0.3\text{–}2.5\,M_J$) | Home habitable moon + eccentric outer moons ($e \in [0.05, 0.25]$) inside giant's $J_2$ well | Deep $J_2$ nodal precession, frequent eclipses/occultations, gravity-assist moon tours |

### 7.2 Mandatory Stability & Playability Validation Gates
A candidate generated system is **rejected and re-rolled** unless it passes all five checks:

1. **Holman–Wiegert Binary Stability:**
   - Circumbinary (P-type) orbits must satisfy $a_p \ge 1.25\,a_{c,\text{P}}(e_{\text{bin}}, \mu_{\text{bin}})$ where $\mu_{\text{bin}} = m_2/(m_1+m_2)$ and $a_{c,\text{P}}$ is the Holman–Wiegert (1999) polynomial critical radius.
   - Circumstellar (S-type) orbits must satisfy $a_p \le 0.80\,a_{c,\text{S}}(e_{\text{bin}}, \mu_{\text{bin}})$.
2. **Mutual Hill-Sphere Separation:**
   For every adjacent pair of planets (or moons around a common host):
   $$R_{H,m} = \frac{a_1 + a_2}{2}\left(\frac{m_1 + m_2}{3 M_{\text{host}}}\right)^{1/3}, \qquad \frac{a_2 - a_1}{R_{H,m}} \ge 8.5$$
3. **Roche Limit Clearance:**
   Every natural satellite and binary planet component must satisfy $r_{\text{peri}} > 2.6\,R_1(\rho_1 / \rho_2)^{1/3}$ to prevent tidal disruption.
4. **Chemical-Propulsion Playability Bound:**
   Home world surface gravity $g_0 \le 25.0\text{ m/s}^2$, low circular orbital velocity $v_{\text{orb}} \le 14.0\text{ km/s}$, and atmospheric Jeans escape parameter $\lambda_J = \frac{G M_p m_{\text{gas}}}{k_B T_{\text{exo}} R_p} > 20$ for the primary atmospheric species (ensuring physically plausible atmospheres).
5. **Direct Numerical N-Body Verification:**
   The C++ core fast-forwards the candidate system for **100 outer-target orbital periods** using the 4th-order Yoshida integrator. Any body experiencing $> 10\%$ semimajor axis drift, $> 0.15$ eccentricity blow-up, or collision/ejection fails validation.

---

## 8. Modular Fidelity Hooks (Post-Milestone 1 Extensibility)

To allow higher-fidelity physics in Milestones 4–5 without rewriting the core integrator, `libsimcore` exposes clean C++20 extension interfaces registered per simulation profile:

| Interface | Milestone 1 Default | Future High-Fidelity Implementation (Milestone 5+) |
| :--- | :--- | :--- |
| `IForceModel` | Point-mass N-body + $J_2$ + 3-DOF/6-DOF aero | Higher-order spherical harmonics ($J_3, J_4, C_{22}, S_{22}$), solar radiation pressure (SRP), third-body tidal drag |
| `IPropellantModel` | Static tank mass, instantaneous settling | Cryogenic boil-off ($\dot{m}_{\text{boil}}(T_{\text{rad}}, \text{insul})$), ullage settling requirements (zero-g restart failures without ullage thrust), slosh pendulum dynamics |
| `IStructuralModel` | Rigid body with scalar $q_{\max}$ and $(q\alpha)_{\max}$ limits | Beam-element bending modes, aeroelastic flutter, pogo longitudinal oscillation coupling with engine feedlines |
| `IThermalModel` | Stagnation-point Sutton–Graves + ablator depletion | Multi-node spacecraft thermal network (radiator panels, solar/albedo/IR view factors, Eclipse cold-soak battery derating) |
