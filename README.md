# Coaxial Dual-Rotor SO(3) Simulink Template

This project builds a Simulink template for a coaxial dual-rotor vectored tilt aircraft using a rotation matrix state `R_EB` instead of Euler-angle attitude states.

Files:

- `init_coax_tiltrotor_params.m`: physical parameters, hover trim, demo references, SO(3) initial state, and controller gains.
- `coax_tiltrotor_rigidbody_rhs.m`: SO(3) nonlinear rigid-body dynamics with state `[r_E; v_B; vec(R_EB); omega_B]`.
- `coax_tiltrotor_controller.m`: hover controller that outputs `[Omega_u; Omega_l; alpha; beta]`.
- `coax_tiltrotor_controller_sfunc.m`: controller wrapper block for Simulink.
- `coax_tiltrotor_rigidbody_sfunc.m`: SO(3) rigid-body plant wrapper block for Simulink.
- `coax_tiltrotor_linear_model.m`: hover small-signal model and control-allocation matrix.
- `coax_tiltrotor_extract_logs.m`: converts Simulink logging outputs to a compact MATLAB struct.
- `coax_tiltrotor_dashboard.m`: 2D mission page built with MATLAB UI components.
- `coax_tiltrotor_animate_rocket3d.m`: license-free 3D rocket-style animation based on MATLAB graphics.
- `coax_tiltrotor_realtime_viewer_sfunc.m`: realtime viewer block that updates during simulation.
- `coax_tiltrotor_plot_trajectory.m`: dedicated 3D/2D trajectory plotting window.
- `build_coax_tiltrotor_simulink_model.m`: automatically creates `coax_tiltrotor_control_dynamics.slx`.
- `run_coax_tiltrotor_demo.m`: builds the model, runs a demo simulation, and plots the results.
- `run_coax_tiltrotor_realtime.m`: builds a lighter realtime model for joystick/manual-control style runs.

Simulink diagram modules:

| Module | Inputs | Outputs | Role |
|---|---|---|---|
| Reference steps | time | `x_ref`, `y_ref`, `z_ref`, `psi_ref` | Creates the demo command sequence. |
| `ref_mux` | four scalar references | `ref_cmd = [x_ref; y_ref; z_ref; psi_ref]` | Packs references for controller, logger, and viewer. |
| `Controller` | SO(3) state `x_rb`, reference `ref_cmd` | `u_cmd = [Omega_u; Omega_l; alpha; beta]` | Computes rotor speeds and series-tilt commands. |
| `CmdMemory` | current `u_cmd` | previous-step `u_cmd` | Breaks the controller/plant algebraic loop and initializes hover command. |
| `SO3RigidBodyPlant` | actuator command `u_cmd` | state `x_rb` | Integrates the SO(3) rigid-body equations. |
| `RigidBodyDemux` | `x_rb` | `rE`, `vB`, `R_EB`, `omegaB` | Splits the state for scopes and diagnostics. |
| `PositionScope` | `rE` | display only | Shows NED position in Simulink. |
| `BodyRateScope` | `omegaB` | display only | Shows body rates `[p; q; r]`. |
| `ref_log`, `u_cmd_log`, `x_rb_log` | reference, command, state | MATLAB workspace logs | Provide data for post-processing plots. |
| `RealtimeViewer` | `x_rb`, `ref_cmd`, `u_cmd` | display only | Opens the realtime MATLAB graphics viewer when enabled. |
| `Real-Time Synchronization` | none | none | Optional realtime-mode block that keeps simulation time aligned with wall-clock time for joystick input. |

Quick start:

```matlab
run_coax_tiltrotor_demo
```

To run with a coarser fixed step of `0.02 s` and realtime pacing:

```matlab
run_coax_tiltrotor_demo(true, 0.02)
```

If you only want a verified non-GUI run:

```matlab
run_coax_tiltrotor_demo(false, 0.02)
```

Realtime/manual-control style run:

```matlab
run_coax_tiltrotor_realtime
```

This builds `coax_tiltrotor_realtime_control.slx` with the Simulink Desktop Real-Time `Real-Time Synchronization` block enabled, workspace logging off, Simulink scopes off, and only the realtime viewer active. The default step is `0.01 s` (100 Hz dynamics) and the viewer refresh is `30 Hz`:

```matlab
run_coax_tiltrotor_realtime(0.01, 300, 30)
```

Joystick mapping in realtime mode:

| Stick motion | Raw axis | Model command |
|---|---:|---|
| Left stick forward/back | `axis_2` | height reference `z_ref` |
| Left stick left/right | `axis_1` | yaw reference `psi_ref` |
| Right stick left/right | `axis_4` | screen-horizontal position reference `x_ref` |
| Right stick forward/back | `axis_5` | screen-vertical position reference `y_ref` |

Important modeling assumptions:

- The point-mass model has been removed; the only plant is the SO(3) rigid-body model.
- The model uses NED/FRD convention: `Z_E` and `z_B` are positive downward.
- Attitude is stored as `R_EB`, mapping body-frame vectors into earth-frame vectors.
- Translational velocity state is body-frame velocity `v_B`.
- Series tilt order is `R_tilt = R_y(alpha) R_x(beta)`.
- Rotor thrust acts along `-n_B`, so hover balance is `T = m g`.
- Euler angles shown in plots are display-only values reconstructed from `R_EB`.
- Simulink cache outputs such as `slprj/` and `*.slxc` are generated files and are ignored by Git.

Controller tuning notes:

- The position loop is a PD loop, not a full PID loop.
- Tuned gains live in `init_coax_tiltrotor_params.m` under `p.ctrl`.
- Acceleration limits are `p.ctrl.acc_limit.xy` and `p.ctrl.acc_limit.z`.
- The current tuning is selected to improve tracking without constantly saturating the 15 deg tilt limit.
