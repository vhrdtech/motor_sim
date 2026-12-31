# Features

Single source of truth for what motor_sim does and what is planned (see [AGENTS.md](AGENTS.md)).

Status: ✅ done, 🚧 partial, 🐛 buggy, 📋 planned, 💡 idea.

## Plant (`MS`)

- ✅ **MS-1 dq PMSM L1**: dq model solved exactly per step (ω frozen at the predicted mid-step speed, rotating
  αβ voltage included; RK4 compared in `tests/discretisation.rs`), average inverter (duty, αβ, phase volts, off;
  SVPWM saturation), mechanics (inertia, viscous and Coulomb friction), loads (constant, viscous, fan, second
  inertia via spring, time profile, dyno speed, locked), sensors (current and Vdc ADC with offsets, noise and
  quantisation, encoder, halls), seeded faults on sensor and inverter paths, DC link Ah/Wh and loss accumulators,
  variable visitor with unit and rate tier, presets (VESC default outrunner, industrial SPM, IPM).
- 💡 **MS-2 BLDC trapezoidal**: BLDC motors on the MS-7 engine: trapezoidal back-EMF as a harmonic spectrum in the
  flux map, per-phase R/L asymmetry in the phase frame, six-step commutation from halls with the floating phase's
  terminal voltage visible (for zero-crossing sensorless controllers).
- 💡 **MS-3 thermal network**: a generic lumped thermal network (N nodes, implicit, ~1 kHz in the multirate schedule)
  for winding, stator, magnet, housing, bearings and the power stage, from a geometry-based template or reduced from
  3D FEM (FEM-16); R, λ, Br and friction follow temperature (MS-11); NTC and thermocouple sensors.
- 💡 **MS-4 DC link**: battery (OCV vs SOC, internal resistance, RC pairs, warming), cable, DC link capacitor with
  ESR, brake chopper and overvoltage in regen, instead of the ideal source.
- 💡 **MS-5 switching inverter**: legs as exact switching segments between known edges (up to ~7 per PWM period),
  each solved exactly, so the CPU path is switching-exact without 1 µs steps; dead time with current-sign-dependent
  voltage and zero-crossing split, sampling instant within the period (with MS-14), phase faults (open phase,
  shorted switch).
- 💡 **MS-6 diode conduction**: with the inverter off or in dead time, the back-EMF drives current through the
  freewheeling diodes once it exceeds the DC link, charging it (today the currents drop to zero).
- ✅ **MS-7 layered flux-state engine**: `Plant<M: Machine>` (`Motor` = `Plant<PmsmParams>`) runs the plant as
  layers (drive, power stage, electromagnetics, mechanics, thermal and NVH slots at integer rate ratios, sensors),
  each its own `Copy` state exchanging plain-data values once per base tick, so a layer can later run elsewhere
  (HIL-13). Electromagnetics is a magnetic two-port generic over its frame (`Dq`, `AlphaBeta`) with flux relative to
  the magnets as state, current from the map, torque from the co-energy and an exponential Rosenbrock step around
  the full 2×2 incremental inductance in closed form, formed as an increment (exact for linear maps, reproducing
  MS-1 to 1e-6 of the peak; second order with maps): `PmsmParams`, `LinearDq`, `LinearAlphaBeta`, `MapMachine` on
  `Grid2`/`Grid3` (feature `maps`). PWM `Carrier` volt-seconds over any interval, so the step is independent of the
  PWM period. Tests: `tests/engine.rs` against MS-1, fine RK4 at 1-50 µs, energy balance with maps, carrier vs
  per-period steps, bit-identical replay. Not yet: a zero-sequence/n-phase frame (MS-16, MS-21) and per-layer cargo
  features beyond `maps` (they come with the thermal and NVH content).
- ✅ **MS-8 cost bench**: `motor_bench` (`just bench`), std only: ns per `Motor::step` per configuration (preset ×
  load × dt × sensors, thread CPU time), MS-7 engine rows (full L, stationary frame, carrier, 2D and 3D maps) and the
  thumbv7em code size of `motor_sim` per cargo feature, against a
  committed `baseline.tsv` that every new configuration adds a row to and that flags a >20% regression. The code
  size is read straight from the `thumbv7em-none-eabihf` rlib with the `object` crate (every allocated,
  executable-or-read-only ELF section summed across the archive's object members) instead of shelling out to
  binutils `size -t`; same byte count, no external tool needed.
- 💡 **MS-9 saturation maps**: ψd, ψq (id, iq) with cross-saturation and incremental inductances from tables (uniform
  grids), saliency that moves with load (for HF-injection sensorless tests).
- 💡 **MS-10 spatial harmonics**: flux and torque maps over rotor angle (dense 3D or 2D + Fourier terms): back-EMF
  harmonics, cogging, torque ripple, radial force waves for NVH.
- 💡 **MS-11 temperature dependence**: copper R(T), magnet λ(T) and coercivity (T), from the thermal network.
- 💡 **MS-12 losses**: AC copper (skin, proximity, PWM ripple), iron loss as a loss current from Steinmetz/Bertotti
  maps (acts on torque and dynamics), magnet eddy loss, mechanical losses; a loss breakdown in `Truth`.
- 💡 **MS-13 demagnetisation**: irreversible demagnetisation as a slow state from the magnet working point (minimum
  B vs id, iq, T from FEM), leaving a permanently weaker motor.
- 💡 **MS-14 MCU peripherals**: what a controller writes and reads, register-like: PWM timer (period, compares,
  centre/edge aligned, dead time), ADC trigger instants and sample-and-hold, shunt topologies (3 and 2 low-side,
  single shunt, inline), encoder/hall timer capture, latencies; `Drive` stays as the convenience.
- 💡 **MS-15 power stage losses**: Rds(on)(T), diode drop, Eon/Eoff tables, gate driver delay, bootstrap droop,
  power stage temperature through MS-3.
- 💡 **MS-16 windings and plant faults**: star, delta (circulating zero-sequence current), open winding; plant faults
  as a third seeded category: open phase, inter-turn short, unbalanced phases, demagnetised pole.
- 💡 **MS-17 hybrid stepper**: two-phase, ~50 pole pairs, detent torque, saturation, H-bridge drive with chopper
  current regulation and microstepping, mid-band resonance, lost steps.
- 💡 **MS-18 can-stack stepper**: PM claw-pole stepper with large detent torque and strong harmonics.
- 💡 **MS-19 brushed DC**: commutator segments, brush contact drop, commutation ripple (for ripple counting),
  armature reaction, H-bridge drive.
- 💡 **MS-20 induction motor**: rotor flux states, saturated magnetising flux, deep-bar ladder, rotor R(T), rotor
  slot harmonics in the current.
- 💡 **MS-21 SynRM**: synchronous reluctance on the flux-map engine with strong cross-saturation; preset and tests.
- 💡 **MS-22 switched reluctance**: phase-frame ψ(i, θ) tables per phase, asymmetric half-bridge converter.
- 💡 **MS-23 other machines**: coreless/slotless, axial flux, voice coil and linear motors.
- 💡 **MS-24 drivetrain**: torsional multi-body chain: inertias, shafts, couplings, gears with ratio, mesh stiffness,
  direction-dependent efficiency and backlash, belts with slip, clutches.
- 💡 **MS-25 friction models**: Stribeck, LuGre (presliding), bearing friction by load, speed and temperature, seals,
  air-gap windage.
- 💡 **MS-26 load library**: propeller CT/CQ tables with inflow, fan and pump curves, robot joint with
  gravity and link inertia, wheel and vehicle, spring, caliper, powder and eddy-current brakes, a second
  plant as dynamometer (motor-as-dyno).
- 💡 **MS-27 rotor dynamics**: lateral (Jeffcott) rotor on bearing stiffness, static and dynamic unbalance, static and
  dynamic eccentricity with unbalanced magnetic pull, bearing defect impulses, balancing.
- 💡 **MS-28 vibration**: modal synthesis of stator and housing driven by radial force waves, torque ripple and
  bearing forces; accelerometer outputs.
- 💡 **MS-29 sound**: electromagnetic noise, PWM whine, bearing, gear mesh and aerodynamic sources rendered to
  pressure at microphone positions at 48 kHz.
- 💡 **MS-30 position sensors**: Hall switches and linear Halls (placement errors, hysteresis), incremental and
  absolute encoders (resolution, eccentricity, interpolation errors, glitches, BiSS/SSI/EnDat-like digital links with
  their latency and CRC), resolvers with an RDC model (excitation, amplitude and phase imbalance, quadrature error,
  tracking loop), magnetic angle sensors (AS5047-like: harmonic errors, latency, stray-field sensitivity), sin/cos
  sensors.
- 💡 **MS-31 high-frequency effects**: winding capacitance to frame, common-mode current, shaft voltage and bearing
  currents, reflected-wave overvoltage on long cables.
- 💡 **MS-32 ADC and current sensors**: every impairment of the measurement chain: sampling aperture and jitter, S/H
  settling, INL/DNL, gain and offset drift with temperature, white and 1/f noise, bandwidth and group delay,
  crosstalk, saturation and recovery, shunt parasitic inductance and kelvin layout, amplifier CMRR and PWM common-mode
  transients, blanking; Hall and fluxgate/closed-loop current sensors (offset, hysteresis, bandwidth, temperature);
  isolated sigma-delta modulators with sinc filters.
- 💡 **MS-33 transistor-level power stage**: MOSFET, GaN and IGBT models from datasheet curves: nonlinear capacitances,
  gate drive and Miller plateau, Rds(on)(T, Id), body diode reverse recovery, switching transients and losses, dv/dt
  and ringing with parasitic loop inductance, as the finest power-stage level.
- 💡 **MS-34 SPICE cross-check**: the same half-bridge and phase-leg circuits run in ngspice side by side (an external
  process, cross-check only) and compared with MS-33 waveforms and losses.
- 💡 **MS-35 Rust circuit solver**: a pure-Rust nonlinear circuit solver (MNA, companion models, adaptive step) for
  power-stage circuits, the long-term path that replaces the ngspice cross-check.
- 🚧 **MS-36 simulation time control**: one explicit simulated clock (in the core: `SimClock`, `Plant::snapshot` and
  `restore` with bit-identical replay, MS-7): faster or slower than real time, pause, single
  step (base step, PWM period, control period), slow motion, snapshots of the whole plant state and rewind by
  deterministic replay (seed + input log); in the core API, the CLI and the twin.

## Model data (`MDL`)

- 💡 **MDL-1 model format**: a motor model as `motor.toml` (parameters with unit, provenance, uncertainty, reference
  temperature, validity range) plus tables, compiled into one versioned shrink_wrap blob that the `no_std` core reads
  zero-copy.
- 💡 **MDL-2 real presets**: documented presets with sources: Prius 2004 IPM benchmark, then datasheet-level motors of
  each family (drone outrunner, QDD-class actuator motor, NEMA17 hybrid stepper, can-stack stepper, brushed DC, small
  induction motor), no hardware assumed.
- 💡 **MDL-3 analytic map generators**: flux maps, harmonics and cogging from a few parameters (saturation knee,
  cross-coupling, EMF spectrum, slot/pole combination), so every feature runs before FEM.
- 💡 **MDL-4 tolerance instances**: Monte Carlo motor instances from the model's uncertainties (magnet strength per
  pole, placement, air gap, resistance).
- 💡 **MDL-5 model upload**: send a model blob to a HIL plant over wire_weaver.
- 💡 **MDL-6 motor_models repo**: the model library and big tables in a separate open-source repo `motor_models` (Roman
  creates it on GitHub when needed), with CI building every model and checking it loads.

## Calibration (`CAL`)

- 💡 **CAL-1 log format**: one format for virtual and real rig logs behind a `LogWriter`/`LogReader` pair: eventfull's
  file format (a PC profile of the wire_weaver logbook format) as the archive, with an experiment metadata record
  (experiment, rig, sensors, motor, temperatures, seed, versions); Parquet as an export.
- 💡 **CAL-2 virtual rig**: a plant, a load motor, rig sensor models (torque sensor, encoder, probes, thermocouples,
  accelerometers, microphones) and experiment scripts writing rig-like logs.
- 💡 **CAL-3 L1 identification**: R, Ld, Lq, λ, inertia, friction, encoder offset from virtual-rig experiments, with
  uncertainty; a CI round trip truth → logs → fit → compare.
- 💡 **CAL-4 flux map identification**: dyno constant-speed current grid for ψ and torque maps, back-EMF harmonics,
  cogging, torque ripple.
- 💡 **CAL-5 thermal identification**: heat steps with resistance thermometry → thermal network fit.
- 💡 **CAL-6 losses and efficiency map**: loss separation and measured efficiency maps.
- 💡 **CAL-7 self-commissioning**: `no_std` on-drive identification like InstaSPIN (Rs, Ls d/q, flux, inertia,
  friction, inverter voltage error), usable in firmware and in `motor_demo`.
- 💡 **CAL-8 validation and model cards**: held-out experiments, waveform, harmonic, efficiency, thermal and spectrum
  metrics, a model card per fitted motor.
- 💡 **CAL-9 family-specific identification**: steppers (detent, holding torque, resonance sweep), brushed DC,
  induction (no-load, locked rotor).
- 💡 **CAL-12 vibration and sound identification**: tap test for modes, run-up order tracking with accelerometers and
  microphones.
- 💡 **CAL-13 real rigs**: adapters for the motor-stand and prop-stand rigs running the same experiment scripts.
- 💡 **CAL-14 stray-field mapping**: a robot arm or hand scanning the motor's external field with a 3D magnetic sensor,
  compared with the FEM exterior field (FEM-20) to correct magnet strength, magnetisation and assembly; a simulated
  scan (path, sensor noise, offset, orientation error) on the virtual rig first.
- 💡 **CAL-15 logs in eventfull**: rig logs and sim traces opened in eventfull_timeline from motor_rig and the twin,
  hours of 100 kHz data zoomable through sampled-series tracks with min/max segmentation.

## Offline field tools (`FEM`)

- 💡 **FEM-10 geometry and windings**: parametric motor geometry (SPM, IPM, slots, magnets) and windings, winding
  function analysis (MMF harmonics, winding factors, cogging orders); the twin draws the same geometry.
- 💡 **FEM-11 2D magnetostatics**: nonlinear A_z solver in Rust (pure-Rust mesh and sparse solver, moving band, Maxwell
  stress and virtual-work torque), the CPU golden model for the GPU backend (FEM-19).
- 💡 **FEM-12 table generation**: forward and inverse flux maps, torque, air-gap force waves and flux density
  waveforms over current and angle, using symmetry and periodicity.
- 💡 **FEM-13 loss post-processing**: iron (Bertotti per element) and magnet eddy losses into loss maps.
- 💡 **FEM-14 skew and end effects**: multi-slice 2D for skew, analytic end-winding inductance.
- 💡 **FEM-15 cross-checks**: the same geometry in FEMM (xfemm or wine) and pyleecan as external cross-checks only, and
  the Prius 2004 published data.
- 💡 **FEM-16 thermal FEM**: 3D heat conduction in Rust on meshes extruded from the 2D motor mesh (a Rust tetra mesher
  later for end windings and housings), model-order reduction into the MS-3 network; a geometry-based network template
  first.
- 💡 **FEM-17 structural modes and radiation**: analytic ring/cylinder modes, FEM modes later, radiation per mode, for
  MS-28 and MS-29.
- 💡 **FEM-18 3D magnetics**: axial-flux and claw-pole machines and end effects, quasi-3D multi-slice first, then an
  own 3D solver; Elmer only as a cross-check.
- 💡 **FEM-19 GPU FEM**: research then build: batched assembly and preconditioned CG over many operating points on one
  mesh (CubeCL, wgpu fallback), GPU CG for 3D thermal and magnetics, mixed precision with CPU refinement; every result
  checked against the CPU golden solver.
- 💡 **FEM-20 exterior stray field**: the motor's external leakage field with an open boundary (shell transformation or
  coupled boundary elements), 2D first, for CAL-14 and for stray-field sensitivity of magnetic angle sensors (MS-30).

## HIL, FPGA and batch (`HIL`)

- 💡 **HIL-7 lockstep HIL**: controller firmware on its MCU triggered by the plant over wire_weaver on simulated
  time, deterministic.
- 💡 **HIL-8 MCU plant**: `motor_sim` on a fast MCU board (STM32H725IG on hand): PWM capture in, DAC or emulated SPI
  ADC, encoder and hall out, 100 kHz for L1/L2.
- 💡 **HIL-9 golden models**: bit-accurate Rust models of every FPGA and GPU path (fixed-point arithmetic, LUT
  interpolation, integrators), the same results checked, so neither is a black box.
- 💡 **HIL-10 FPGA plant**: electrical layer and gate capture on an FPGA at 50-200 ns steps from the same model blob;
  SystemVerilog base, higher-level HDL approach still to be decided; Efinix preferred, Xilinx for big designs.
- 💡 **HIL-11 batch runs**: parameter sweeps and Monte Carlo on all cores (rayon); GPU through the same `no_std` core
  later, checked against the CPU run.
- 💡 **HIL-12 live rig twin**: a fitted model running beside the real motor on the same inputs, residuals live and in
  rig CI.
- 💡 **HIL-13 flexible partitioning**: any layer anywhere: in process, another process, another PC, an MCU or FPGA
  plant, a GPU or a real rig, over one transport trait (in process, or wire_weaver over IPC, UDP, USB) carrying the
  layer boundary structs and the simulated clock; lockstep keeps split runs deterministic.

## Control theory toolkit (`CTL`)

- 💡 **CTL-1 delays and linearisation**: the digital drive's delay chain modelled end to end (ADC sampling,
  computation, PWM update, transport) and linearisation of plant + controller around an operating point into a
  discrete state-space model.
- 💡 **CTL-2 analysis plots**: Bode, Nyquist and Nichols, gain, phase, delay and modulus margins, step and disturbance
  responses, sensitivity functions, in the library, CLI and twin.
- 💡 **CTL-3 controller comparison**: a controller library (PID, ADRC, FOC variants, MPC, sliding mode, observers)
  compared on the same plant, scenarios and metrics.
- 💡 **CTL-4 frequency-response measurement**: injection (sine sweep, multisine, PRBS) in the simulated drive exactly
  as on a rig, FRF estimation checked against CTL-1.
- 💡 **CTL-5 reference controllers**: vendor controllers (TI boards with InstaSPIN/FAST) driving the plant over HIL,
  compared with ours on the same metrics.

## Demo (`DEMO`)

- ✅ **DEMO-1 Motor controller demo**: `motor_demo` (+ `motor_demo_api`), a VESC-like FOC controller on `motor_sim`
  with 52 `+observe` properties in three trait levels by rate tier (25 kHz, 1 kHz, 50 Hz), their values `ww_si`
  quantities, on simulated time faster or slower than real time, in-process and over UDP; the `motor_demo` CLI
  observes chosen sets at chosen rates and shows achieved rates, bytes against the budget, missed sends and the cost
  as one `StreamData` per value. Every `foc` property and `control`'s 13 measured values are `+observe+batched`
  (API-41/API-39): `samples:20ms` observes every sample in batches instead of one update each; `foc` writes its
  values into wire_weaver observe cells (API-50, a ring of atomics, as a FOC interrupt would), `control` feeds its
  sampler once per tier, the same wire either way. Moved from wire_weaver (its EX-11) with history
  (18 Oct 2026); docs page: wire_weaver `docs/examples/motor_demo.md`, batching: wire_weaver
  `docs/api/batching.md`.
- ✅ **DEMO-14 arming and ramp**: a program arms `control` of `motor_demo` to drive (wire_weaver SRV-122), reading and
  observing need no arming; when it disarms, or is gone for 1 s, the setpoint ramps to zero over 1 s and the drive is
  switched off; `control.arming.state` shows who has the level and how the last arming ended.
- 💡 **DEMO-2 Bevy twin**: `motor_twin`, a 3D digital twin in Bevy on top of `motor_sim`, connected through the HIL-13
  transport (plant in process, in another process, on a HIL plant or a real rig): the motor from FEM-10 geometry,
  rotor in slow motion or strobe, dq phasors, heat colours, the load, egui plots and controls, time controls (MS-36);
  its heavy dependencies are why the demo lives in this repo. 🚧 First slice: `motor_twin` loads
  a motor from CAD (DEMO-13), the rotating group spinning kinematically at a set rpm, role toggles, exploded view,
  cutaway, orbit camera, egui controls, headless PNG screenshots; the state source (HIL-13) is next.
- 💡 **DEMO-8 field view**: flux density on the cross-section from FEM field tables, live with the operating point.
- 💡 **DEMO-9 twin sound**: MS-29 microphone signals played as spatial audio.
- 💡 **DEMO-10 rig scene**: the motor-stand with sensors, cameras and lights; a real rig's live data beside the twin.
- 💡 **DEMO-11 WASM**: core and twin in the browser, nothing to install.
- 💡 **DEMO-12 replay and faults**: deterministic replay from seed and input log, fault injection from the UI.
- ✅ **DEMO-13 motor from CAD**: `motor_cad`, a pure-Rust import of STEP assemblies (monstertruck for B-rep and
  meshing, our own pass for colours, layers and units) into parts classified by role (shaft, rotor, magnet, stator,
  winding, bearing, housing, fastener, PCB, wiring, sensor) from layered evidence with a confidence: an override file,
  `[role]` tags (the naming convention for Roman's SolidWorks/FreeCAD models), keywords in several languages, colours,
  and geometry about the motor axis (slot and pole counts, rings of similar parts, bearings from balls, lamination
  stacks); a report, a
  scene as glTF with roles in the extras; parametric test motors (12N14P outrunner, NEMA17 hybrid stepper) written to
  STEP. The convention and STEP export: `motor_cad/README.md`. Fused single solids are not split.

## CLI (`CLI`)

- 💡 **CLI-2 motor CLI**: `motor` with model build/check/show, fem, ident, rig, validate and bench subcommands
  (completions, colour, progress bars, `--version`).
- ✅ **CLI-3 motor_cad CLI**: `motor_cad import FILE [--glb] [--report]`, `init-overrides`, `gen`; completions with
  STEP files, colour, spinner, `--version` with SHA (DEMO-13).

## Education (`EDU`)

- 💡 **EDU-6 Python wrapper**: `motor_py` (PyO3, maturin, uv) over the core, models, identification and the
  virtual rig, for notebooks.
- 💡 **EDU-7 lab book**: a Typst lab book with step-by-step labs on the core, the twin and the notebooks.
- 💡 **EDU-8 reproducible labs**: seeded runs with expected answers and a checker.
- 💡 **EDU-9 preset docs**: every preset documented with its real parameters and sources.
- 💡 **EDU-10 student rig**: maybe a cheap student motor stand later; nothing assumes particular student hardware.
- 💡 **EDU-11 docs**: all material in Typst (built by an internal docs pipeline), online docs in Zensical.
