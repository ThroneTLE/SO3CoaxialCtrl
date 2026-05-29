# MATLAB Source Layout

The root folder is kept for Simulink users: open the `.slx` models there first.
These folders contain the MATLAB implementation behind those models.

- `control/`: modular physical-command controller, S-Function, and hover linear model.
- `dynamics/`: SO(3) rigid-body dynamics and plant S-Function.
- `airframe/`: measured mass, inertia, and lever-arm defaults.
- `actuation/`: motor Hammerstein table, servo geometry, and actuator helpers.
- `common/`: shared SO(3), wrapping, and limiting utilities.
- `simulink/`: programmatic model builder and Simulink adapter S-Functions.
- `visualization/`: log extraction, plots, dashboards, and viewers.
