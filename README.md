This branch is ONLY for testing, this should never ever merge to main or anything else, only for extracrting data from other runnung branches

# Daedalia Physics Sim

Daedalia is a native C++20 flight-simulation sandbox for programmable sensors and flight controllers. JSBSim provides the aircraft dynamics and ground reactions; SDL3, OpenGL, and ImGui provide the interactive interface.

The current aircraft are an F450 quadcopter and a Cessna 172, both backed by bundled JSBSim models and rendered as simple representative geometry driven by live simulation state.

## Build and run

Requires CMake 3.24+, a C++20 compiler, Python 3, and OpenGL development libraries. CMake downloads JSBSim, SDL3, GLM, glad, and ImGui during the first configuration.

```sh
cmake -S . -B build
cmake --build build -j4
./build/daedalia
```

Choose an aircraft in the startup menu, or launch one directly:

```sh
./build/daedalia --aircraft f450
./build/daedalia --aircraft c172
```

JSBSim aircraft, engine, and system data are copied to `build/jsbsim-data` during configuration. Keep that directory with the executable.

To give an editor the exact CMake include paths:

```sh
cmake -S . -B build -DCMAKE_EXPORT_COMPILE_COMMANDS=ON
```

This writes `build/compile_commands.json`.

## Runtime

The startup menu selects an aircraft. The Physics panel selects one of that aircraft's available controllers:

- F450: demo, angle, horizon, position hold, and NN altitude placeholder
- C172: direct

The application supports keyboard controller input, a right-mouse camera, pause, single step, reset, aircraft follow, and configurable simulation frequency. The simulation/controller/sensor tick defaults to 60 Hz and can be set from 1 to 240 Hz. JSBSim uses smaller internal integration steps where required by the aircraft definition.

## Architecture

`src/aircraft/` defines each aircraft, including its JSBSim model, startup conditions, actuator bindings, visual parts, and selectable controllers.

`src/physics/` owns JSBSim and native simulation state. 

`src/sensors/` publishes programmable sensor samples. 

`src/controllers/` owns the shared `ControllerInput` / `ControllerOutput` contract. 

`src/app/` owns the fixed-step loop, UI, camera, and OpenGL renderer.

Controllers receive sensor samples rather than `AircraftState`. Simulation state remains available to the backend, sensors, renderer, and debug UI.

## Units and frames

Controller-facing values retain JSBSim-native units:

- Position: feet
- Velocity: feet per second
- Specific force: feet per second squared
- Pressure: pounds per square foot
- Angular rate: radians per second

Body axes are forward, right, down. World position and velocity use local north, east, down (NED). The renderer converts those frames into its right, up, back display frame.

The supplied IMU, GPS, barometer, and magnetometer models are ideal at present: they have no modeled noise, latency, bias, quantization, dropout, or GPS error.

## Checks

```sh
./build/daedalia --smoke-test --aircraft f450
./build/daedalia --smoke-test --aircraft c172
ctest --test-dir build --output-on-failure
```

The smoke checks cover model loading, stepping, finite state, sensor publication, basic controller commands, reset, and frequency changes. They do not validate controller tuning or flight stability.

## Experimental geometry drones

One of the defining features of this sim is the capability of defining custom geometry for experimental rotor craft. 

The coolest one so far has been the triangular bipyramid drone, a custom-aircraft concept based on a 6 face triangular bipyramid geometry, for wich it used all its faces to maintain altitude at any orientation. It is maintained on a separate branch. It is not part of the aircraft list in this branch yet.

## Headless altitude recording

```sh
./build/daedalia --altitude-test f450 position-hold 30
```

Arguments are aircraft, controller, and positive duration in simulated seconds.
F450 controllers: `demo`, `angle`, `horizon`, `position-hold`. C172: `direct`.
Runs without a window or keyboard input, as fast as possible, using normal startup conditions.
Controllers requiring manual arming or throttle may remain idle.

Each run creates a CSV such as `outputs/f450_position-hold_1.csv` and prints its path.
Numbering starts at 1 and continues above the highest existing CSV or PNG number for that aircraft/controller pair.
Only filenames are inspected; older timestamp-named files are left untouched.
The output directory is relative to the launch directory.
Columns are `time_seconds,height_change_ft`: true altitude change from the starting position, positive upward.
Samples include time zero and every 60 Hz tick through the last tick at or before the requested duration.
Durations shorter than one tick produce only the initial sample.
The flag cannot be combined with `--aircraft` or `--smoke-test`.

Add `--plot` to save a PNG graph beside the CSV:

```sh
./build/daedalia --altitude-test f450 position-hold 30 --plot
python3 outputs/plot_altitude.py outputs/your_recording.csv
```

The plotting helper lives in `outputs/plot_altitude.py`; generated CSVs and PNGs are ignored by Git.
It requires Matplotlib in the Python interpreter selected by CMake (`Python3_EXECUTABLE`).
C++ launches that interpreter after closing the CSV, waits for the script, and reports plotting failures while preserving the CSV.
The script uses a headless backend; no display is required. Keep the source plotting script available at its configured path.

## F450 trajectory baseline

```sh
./build/daedalia --trajectory-test f450 position-hold
./build/daedalia --trajectory-test f450 position-hold --mass-kg 1.6
```

Each command flies 60 simulated seconds at 60 Hz. The optional mass is the
total empty mass in kilograms (default 1.4). The model retains its stock
center of gravity and rotational inertia.

The targets in feet (north, east, height above launch) are (0, 0, 10) at
startup, (0, 0, 15) at 15 seconds, (10, 0, 15) at 30 seconds and (0, 5, 10)
at 45 seconds. Height uses the barometer and vertical speed is positive up.
Each numbered CSV in `outputs/` pairs the sensor readings at the start of a
tick with the commands applied during that tick. The console reports altitude
RMSE per segment and mean collective and vertical speed from 10 to 15 seconds.

Run the NN altitude placeholder with:

    ./build/daedalia --trajectory-test f450 nn-altitude --mass-kg 1.6

The NN controller defaults to a zero throttle command until a training command is supplied.


## Altitude training environment

`training.altitude_env.AltitudeEnv` provides a dependency-free Python interface to the
headless F450 simulation. Build the simulator first, then for example:

```python
from training.altitude_env import AltitudeEnv

with AltitudeEnv(seed=42, fixed_mass=1.5) as env:
    observation, info = env.reset()
    done = False
    while not done:
        observation, reward, done, info = env.step(0.4)
```

Without `fixed_mass`, each reset samples uniformly from `mass_range=(1.2, 1.8)` kg.
`reset(seed=..., mass=...)` optionally reseeds and overrides the mass for that episode.
Each observation contains one frame: height error in feet, upward GPS speed in feet
per second, and the preceding throttle command before tilt compensation. The previous
command is zero at reset.

Each step advances 1/60 second, returns the next observation and its negative squared
height error as reward, and ends at 3,600 steps. Target changes apply to the observation
at their trajectory tick, including the final target at tick 2400. `info` includes
`tick`, `target_index` (0–7), and the actual `mass_kg`. The PID trajectory command
above remains available for comparison. The environment does not require Gymnasium.

## Train and evaluate the recurrent altitude policy

From the repository root, build the simulator and install the training dependency
in a Python environment:

```sh
cmake --build build
python -m pip install --index-url https://download.pytorch.org/whl/cpu -r training/requirements.txt
python -m training.train_altitude --updates 100 --seed 42
```

The full-throttle variant is also available at
`python -m training.full-throttle.train`, which defaults to
`outputs/training/full-throttle/`. The base-throttle variant shares the
same PPO loop. Its separate controller uses `NN base throttle + PID correction`
with the existing position-hold PID gains and motor mixer. The pretrained actor
outputs the PID baseline of `0.40675` for every input. Generate that checkpoint
once, then start PPO or evaluate it with:

```sh
python -m training.base-throttle.pretrain
python -m training.base-throttle.train --init-from outputs/training/base-throttle/pretrained.pt --updates 100
python -m training.base-throttle.train --evaluate outputs/training/base-throttle/best.pt
```

The base-throttle command saves its runs under `outputs/training/base-throttle/`
by default. In the simulator UI, selecting **F450 NN base throttle + PID** uses
the PID baseline until a base command is supplied by the training interface.

The policy uses a 16-unit GRU and a 16-unit dense layer. Its hidden state resets
between flights. Each PPO update follows four complete flights and prints return,
altitude error, throttle, losses, and rollout speed. The latest policy is saved in
`outputs/training/full-throttle/latest.pt`.

For PPO fine-tuning from the pretrained controller:

```sh
python -m training.train_altitude --init-from outputs/training/full-throttle/pretrained.pt --updates 5 --output-dir outputs/training/full-throttle/warm_ppo
python -m training.train_altitude --evaluate outputs/training/full-throttle/warm_ppo/best.pt
```

Each PPO flight draws a new route seed from the run's seeded generator. At
10, 15, 20, 25, 30 and 35 seconds, the simulator selects the corresponding
waypoint from that flight's route: north/east within ±15 ft and height 6–20 ft,
with at least 3 ft between consecutive heights for these six draws. Flights
start at a target of (0, 0, 10) ft and return there at 40 seconds. To replay
a flight, pass its reset information's mass and trajectory seed to
`env.reset(mass=..., trajectory_seed=...)` with the same waypoint bounds.

The trainer measures deterministic mean RMSE on three fixed random routes
(seeds 0, 1 and 2 at 1.2, 1.5 and 1.8 kg respectively) before
training and after every update. `best.pt` retains the lowest-scoring weights,
including the starting policy and any previous best in that output directory.
`latest.pt` holds the most recent update. Loading weights starts a new optimizer.

On normal completion or Ctrl+C, the trainer archives the run in `runs/run_1/`,
`runs/run_2/`, and so on under the output directory. A run with 157 completed
updates produces `best_157_updates.pt` and `latest_157_updates.pt`. The best
checkpoint holds the run's lowest validated RMSE. The latest checkpoint holds
the most recent completed update or the starting weights if no update finished.
If the first validation is interrupted, the archive has only `latest_0_updates.pt`.

```sh
python -m training.train_altitude --evaluate outputs/training/full-throttle/latest.pt
python -m unittest discover -s tests -p altitude_policy_test.py
```

The standalone evaluation and default plots use the original hardcoded route.
Evaluation flies at 1.4, 1.5, and 1.6 kg and reports altitude RMSE and wall time per
tick. Tick time includes the network and simulator round trip.

To plot the fixed trajectory at the same mass for PID and any saved policies:

```sh
python -m pip install matplotlib
python -m training.plot_trajectory --mass-kg 1.5 \
  outputs/training/full-throttle/pretrained.pt outputs/training/full-throttle/warm_ppo/best.pt
```

Each comparison saves to the next available numbered PNG, starting with
`outputs/training/full-throttle/trajectory_comparison_1.png`. It shows altitude and the target
steps, with RMSE in the legend. Add checkpoint paths to compare more snapshots.

To compare the PID-initialized base-throttle policy with PID:

```sh
python -m training.plot_trajectory --controller base-throttle \
  --output outputs/training/base-throttle/trajectory_comparison.png \
  outputs/training/base-throttle/pretrained.pt
```

Each graph also saves a CSV with the same number, containing time, target height,
and each plotted controller’s altitude in feet. Pass `--trajectory-seed 44017`
to plot the supplied policies on a repeatable random route.
