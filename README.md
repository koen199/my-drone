# Drone control system

## Build and run the simulation

This runs the CMake `host` workflow (configure, build `sim_interface.dll` with Ninja + gcc, run the C unit tests) and then the closed-loop simulation:

```powershell
.\run_simulation.ps1
```

Arguments are passed through to the simulator, e.g. `.\run_simulation.ps1 --duration 10 --no-noise`.
If script execution is blocked, run it as `powershell -ExecutionPolicy Bypass -File .\run_simulation.ps1`.

Equivalent one-liner for bash:

```sh
cmake -S control_system/sim_interface --preset host && cmake --build control_system/sim_interface/build/host && uv run python -m simulator.simulate
```

Plots are written to `simulator/output/` (`closed_loop.png`/`.html`, `acceleration.png`/`.html`).

Options for `simulator.simulate`: `--duration S`, `--no-noise`, `--no-plot`, `--dll PATH`.

To fly without a sensor, e.g. indoors without GPS: `--no-gps-update`, `--no-mag-update`, `--no-baro-update`.
`--no-flight-accel-update` limits the accelerometer correction to the ground (disarmed).
For example: `.\run_simulation.ps1 --duration 60 --no-gps-update --no-mag-update`.
