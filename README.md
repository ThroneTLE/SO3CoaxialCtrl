# Coaxial Dual-Rotor SO(3) Simulink Template

This project is organized for Simulink-first reading. Open the model files in
the root folder first; the MATLAB source behind the blocks is grouped under
`src/`.

## Main Simulink Files

- `coax_tiltrotor_control_dynamics.slx`: demo model with logging and scopes.
- `coax_tiltrotor_realtime_control.slx`: realtime/manual-control model.
- `init_coax_tiltrotor_params.m`: physical parameters, controller gains,
  joystick mapping, initial state, and viewer settings.
- `run_coax_tiltrotor_demo.m`: rebuilds and runs the demo model.
- `run_coax_tiltrotor_realtime.m`: rebuilds and starts the realtime model.
- `startup_coax_tiltrotor_project.m`: adds `src/` folders to the MATLAB path.

If you open an `.slx` directly from the file browser, run this first:

```matlab
startup_coax_tiltrotor_project
```

The run scripts call it automatically.

## Source Folders

- `src/control/`: modular physical-command controller and S-Function wrapper.
- `src/dynamics/`: SO(3) rigid-body equations and plant S-Function.
- `src/airframe/`: measured mass, inertia, center-of-gravity, and lever arm.
- `src/actuation/`: motor thrust table, servo geometry, and actuator helpers.
- `src/common/`: SO(3), angle wrapping, and saturation helpers.
- `src/simulink/`: programmatic model builder and Simulink adapter blocks.
- `src/visualization/`: log extraction, summary plots, dashboards, and viewers.
- `reference/`: calibration/reference models that are not main entry points.
- `tools/codegen/`: optional MATLAB Coder experiment for the controller.

Generated/cache outputs such as `slprj/`, `*.slxc`, root `codegen/`, and
`tools/codegen/generated/` are ignored by Git.

## Quick Start

Run the normal demo:

```matlab
run_coax_tiltrotor_demo
```

Run with a coarser fixed step of `0.02 s` and realtime pacing:

```matlab
run_coax_tiltrotor_demo(true, 0.02)
```

Run a non-GUI smoke test:

```matlab
run_coax_tiltrotor_demo(false, 0.02)
```

Run PX4-style stabilized mode without position odometry:

```matlab
data = run_coax_tiltrotor_stabilized_demo(false, 0.02);
plot(data.t, data.est_dbg(:, 6:7)); grid on
legend('Ixx hat', 'Iyy hat')
```

In stabilized mode `ref_cmd` means normalized sticks:
`[roll_stick; pitch_stick; throttle_stick; yaw_stick]`.

Run realtime/manual-control mode:

```matlab
run_coax_tiltrotor_realtime
```

or:

```matlab
run_coax_tiltrotor_realtime(0.01, 300, 30)
```

## Simulink Diagram Modules

| Module | Inputs | Outputs | Role |
|---|---|---|---|
| Reference steps | time | `x_ref`, `y_ref`, `z_ref`, `psi_ref` | Creates the demo command sequence. |
| `ref_mux` | four scalar references | `ref_cmd = [x_ref; y_ref; z_ref; psi_ref]` | Packs references for controller, logger, and viewer. |
| `Controller` | SO(3) state `x_rb`, reference `ref_cmd` | `u_cmd = [T_total_N; M_yaw_Nm; alpha; beta]`, `est_dbg` | Computes physical thrust, yaw moment, series-tilt commands, and estimator monitor values. |
| `CmdMemory` | current `u_cmd` | previous-step `u_cmd` | Breaks the controller/plant algebraic loop and initializes hover command. |
| `SO3RigidBodyPlant` | actuator command `u_cmd` | state `x_rb` | Integrates the SO(3) rigid-body equations. |
| `RigidBodyDemux` | `x_rb` | `rE`, `vB`, `R_EB`, `omegaB` | Splits the state for scopes and diagnostics. |
| `PositionScope` | `rE` | display only | Shows NED position in Simulink. |
| `BodyRateScope` | `omegaB` | display only | Shows body rates `[p; q; r]`. |
| `ref_log`, `u_cmd_log`, `x_rb_log`, `est_dbg_log` | reference, command, state, estimates | MATLAB workspace logs | Provide data for post-processing plots and estimator convergence checks. |
| `RealtimeViewer` | `x_rb`, `ref_cmd`, `u_cmd` | display only | Opens the realtime MATLAB graphics viewer when enabled. |
| `PoseFor6DoFAnimation` | `x_rb` | `position`, `euler` | Converts the SO(3) state to native animation inputs. |
| `Aerospace6DoFAnimation` | `position`, `euler` | display only | Native Aerospace Blockset realtime 6DoF animation. |
| `Real-Time Synchronization` | none | none | Optional realtime-mode block that keeps simulation time aligned with wall-clock time for joystick input. |

## Joystick Mapping

| Stick motion | Raw axis | Model command |
|---|---:|---|
| Left stick forward/back | `axis_2` | height reference `z_ref` |
| Left stick left/right | `axis_1` | yaw reference `psi_ref` |
| Right stick forward/back | `axis_4` | forward position reference `x_ref` |
| Right stick left/right | `axis_5` | right position reference `y_ref` |

The calibration model used to derive this mapping is kept at
`reference/test_shoubing_calibration.slx`.

## Modeling Assumptions

- The point-mass model has been removed; the only plant is the SO(3) rigid-body model.
- The model uses NED/FRD convention: `Z_E` and `z_B` are positive downward.
- Attitude is stored as `R_EB`, mapping body-frame vectors into earth-frame vectors.
- Translational velocity state is body-frame velocity `v_B`.
- Series tilt order is `R_tilt = R_y(alpha) R_x(beta)`.
- Rotor thrust acts along `-n_B`, so hover balance is `T = m g`.
- The controller/plant command interface is physical: total thrust in newtons,
  yaw moment in N*m, and alpha/beta tilt angles in radians.
- Euler angles shown in plots are display-only values reconstructed from `R_EB`.

## Controller Tuning Notes

- The position loop is a PD loop, not a full PID loop.
- Tuned gains live in `init_coax_tiltrotor_params.m` under `p.ctrl`.
- Acceleration limits are `p.ctrl.acc_limit.xy` and `p.ctrl.acc_limit.z`.
- V1 adaptive control estimates conservative scale and bias terms, and logs a
  simple RLS estimate of `Ixx/Iyy` for scope-visible excitation experiments.
