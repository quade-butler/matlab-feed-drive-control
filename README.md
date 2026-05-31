# Feed-Drive Control Simulation in MATLAB

## Objective

This is a project from 2022 that simulates tracking control for a two-axis (XY) feed drive system using classical, feedforward, sliding mode, and adaptive sliding mode controllers. The code is intended to demonstrate control system modeling for nonlinear dynamic systems with friction, cutting force disturbances, actuator saturation, and model mismatch.

## Models

The plant model represents ball screw feed drive dynamics with equivalent inertia, viscous damping, Coulomb friction, and Stribeck friction options. Reference trajectories include a circular path and a sharp-corner path.

## Controllers Implemented

- PID
- P-PI
- ZPET with closed-loop D(z) compensation
- Sliding mode control (SMC)
- Sliding mode control with uncertainty compensation (SMCU)
- Adaptive sliding mode control (ASMC)
- Adaptive sliding mode control with uncertainty compensation (ASMCU)

## MATLAB Requirements

- MATLAB R2020a or newer
- Control System Toolbox for `ss`, `c2d`, `tf`, `pzmap`, and `minreal`
- Statistics and Machine Learning Toolbox only for `examples/main_ASMC_design.m`, which uses `normrnd`

## Reproducible Usage

Run the default deterministic demo:

```matlab
results = main;
```

Run a custom single-controller scenario:

```matlab
setupFeedDrivePath();
config = defaultConfig();
config.controller = "ASMCU";
config.trajectory = "sharp";
results = runFeedDriveSimulation(config);
plotSimulationResults(results);
```

Run all implemented controllers on the circular trajectory:

```matlab
setupFeedDrivePath();
config = defaultConfig();
config.controller = "all";
config.trajectory = "circle";
results = runFeedDriveSimulation(config);
plotSimulationResults(results);
```

Save generated figures under `outputs/`:

```matlab
setupFeedDrivePath();
config = defaultConfig();
config.saveFigures = true;
results = runFeedDriveSimulation(config);
plotSimulationResults(results);
```

The simulation API is non-interactive. Configuration options are readable strings and logical values rather than numeric prompts.

## Repository Structure

- `main.m` runs the default deterministic demo.
- `setupFeedDrivePath.m` adds `src/` to the MATLAB path for custom runs.
- `src/defaultConfig.m` defines the public configuration options.
- `src/runFeedDriveSimulation.m` contains the canonical closed-loop simulation.
- `src/plotSimulationResults.m` plots trajectories, tracking error, and actuator input.
- `runSmokeTests.m` runs basic regression checks for the public API.
- `src/generateReferenceTrajectory.m`, `src/circleRef.m`, and `src/sharpRef.m` generate reference trajectories.
- `src/plant.m`, `src/asmc.m`, `src/smc.m`, `src/uncert.m`, `src/zpet.m`, `src/pidfn.m`, and `src/computePerformanceMetrics.m` implement plant, controller, and metric calculations.
- `examples/` contains exploratory scripts for open-loop response, trajectory generation, friction plots, cutting force, and ASMC design.

## Results Structure

`runFeedDriveSimulation` returns a struct with:

- `results.config`
- `results.time`
- `results.reference.x`, `results.reference.y`
- `results.position.x`, `results.position.y`
- `results.error.x`, `results.error.y`, `results.error.contour`
- `results.input.x`, `results.input.y`
- `results.metrics`

Positions and errors are reported in meters. Inputs are reported in amperes after dividing controller force by the axis motor force constant.

## Smoke Tests

After changing controller or plant logic, run:

```matlab
runSmokeTests
```

The smoke tests run the default scenario, each controller individually, all controllers on both trajectories, and invalid configuration handling.

## References

The adaptive sliding-mode controller is based on:

Msukwa, M. R., Nshama, E. W., & Uchiyama, N. (2020). Adaptive sliding mode control with feedforward compensator for energy-efficient and high-speed precision motion of feed drive systems. IEEE Access, 8, 43571-43581. https://doi.org/10.1109/ACCESS.2020.2977395
