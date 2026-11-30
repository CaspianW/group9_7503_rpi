# Jazzy / Harmonic simulation

Current setup, mapping and mission commands are documented in the repository's `docs/DEPLOYMENT.md`.

```bash
bash scripts/run_sim.sh full
bash scripts/run_sim.sh front120
python3 scripts/validate_sim.py --mode full --output /absolute/new/evidence/full
```

The robot has a vertical top platform, 0.07865 m stroke, 0.285 x 0.256 m body, and a 0.1717 m collapsed / 0.25035 m extended envelope. Rack pickup requires camera confirmation, physical alignment and measured lift position. Do not infer success from a launch exiting or Nav2 returning success: inspect `physical_result.json`.

`field_config.yaml` controls world rack/board positions and sample QR strings. Run `ros2 run jar_gazebo generate_field` after changing it. Mapping uses `sim_slam.launch.py`; the committed default map is explicitly generated from walls, not a measured SLAM map.
