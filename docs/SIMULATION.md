# Simulation and Replay

## Kinematic simulator

The kinematic simulator has no hardware dependencies. It generates a synthetic `SensorFrame` and advances a simple skid-steer vehicle model.

```powershell
cd caterpillar_autonomy
python main_sim.py
python main_sim.py --clean --stage 4
python main_sim.py --depth --yolo --vo
python main_sim.py --speed 3
python main_sim.py --imu-mount 90 0 180
python main_sim.py --no-autostart --port 8770
python main_sim.py --record
```

Default stage is 6 and the mission starts automatically. Setup-tab edits immediately change the simulated world.

The simulator is useful for missions, search, SLAM, filtering, dashboard and A* behavior. It is deliberately simplified: no rocks are rendered in the camera image, and simulated YOLO uses ground truth instead of a learned image model.

## Webots

Generate the arena world from the current layout:

```powershell
python tools/make_world.py
```

Open `worlds/lunar_arena.wbt`, ensure the robot controller is `caterpillar_controller`, and press play. The dashboard is available at `http://127.0.0.1:8765`.

Webots and the internal core use the same internal x-right/y-up coordinate convention. The world generator converts the top-left layout convention and applies the real tag normal direction.

Use flat generated tags for exact tag positions. The old AdvertisingBoard-based tags are less reliable and may place the board face away from the nominal pole position.

## Replay

A recorded run can be replayed through `main_replay.py` or `tools/replay.py`.

```powershell
python main_replay.py
python main_replay.py recordings/<name>.jsonl
python main_replay.py recordings/<name>.jsonl --speed 2
python main_replay.py recordings/<name>.jsonl --loop
python tools/replay.py recordings/<name>.jsonl --plot
```

Replay loads world snapshots, samples and events. It is useful for comparing configuration changes, without sending motor commands.

## Recording

Enable recording with `--record` or the dashboard REC button:

- `main_real.py --record`
- `main_sim.py --record`
- the Webots/App dashboard recording control

Recordings are stored under `caterpillar_autonomy/recordings/`. Run logs are separate runtime JSONL files under `caterpillar_autonomy/logs/`.

## Run analysis

```powershell
python tools/plot_run.py <run-jsonl>
python tools/filter_eval.py
python tools/bench_filters.py
python tools/bench_vision.py
```

Use the run dashboard or run-log tools to inspect activity, path, timing and sensor state. Replay is not a substitute for hardware validation.

## Development rules

- tune real-rover numbers only after a real-floor result exists
- use a seed for repeatable simulator experiments
- keep tests isolated with the temporary config/data directories
- do not compare simulator sand or camera behavior directly with rover behavior
- verify hardware discrepancies on the laptop first, then deploy again
