# Holonomic navigation with native body shadows

The complete native CAD comparison on 2026-10-25 passed both controllers:

| Measured metric | Original RPP | Omni MPPI |
| --- | ---: | ---: |
| Complete task time | 131.0 s | 125.8 s |
| Near-stationary rotation episodes | 13 | 8 |
| Near-stationary rotation time | 24.8 s | 17.6 s |
| Total absolute yaw change, including moving turns | 34.073 rad | 26.283 rad |
| Travel distance | 15.071 m | 14.937 m |
| Reverse time | 2.8 s | 6.0 s |
| Lateral time (can overlap forward/reverse) | 3.0 s | 56.4 s |

Time reduced by **5.2 s (3.97%)**, with five fewer rotation episodes and **22.86%**
less absolute yaw change. Both completed A, D, C, B with exactly one final END,
no recorded wall contact and no transport floor touch. Speed limits and the
required drop/camera headings explain why reducing pivot time does not yield
an equal reduction in total mission time. This is one controlled simulation
pair, not a statistical reliability estimate. Raw comparison, videos and decode
checks are linked in [the validation record](VALIDATION.md).

Native navigation defaults to `controller_mode:=omni`. The global NavFn A*
planner produces a collision-free XY reference path. The Jazzy MPPI controller
then scores joint `(vx, vy, wz)` trajectories using the `Omni` model, so forward,
reverse, lateral and combined translations compete without requiring the body
to face every path segment. No forward-preference or path-heading critic forces
a half turn before reverse/lateral travel. Goal-angle cost encourages the
required camera/drop orientation while still translating. The mission retains
its final encoder heading check, rack QR docking and verified lift sequence.

`nav2_omni.yaml` is supplied for simulation and hardware, with 0.28 m/s forward,
0.18 m/s reverse/lateral and 0.8 rad/s yaw limits. Candidate trajectories use the
costmap footprint, including the published loaded rack outline. The single
actuator writer remains `motion_supervisor`; MPPI never bypasses it.

## Occlusion safety

The immutable mapping-stage self-filter is reused. Its masked rays remain NaN,
not free space. Native side/rear translation requires at least ten rays and 60%
usable measurements in a +/-35 degree cone along the requested translation.
This only confirms some directional observability: it does not prove that an
obstacle cannot hide behind a support. All motion still checks live laser
points against the swept chassis/load outline. Side/rear translation also
requires a fresh costmap and a collision-free sweep; unknown and out-of-map
cells block movement. Sensor/command watchdogs and missing/invalid profiles stop
motion as before. The legacy front120 mode retains its historical map-guarded
lateral policy and reverse prohibition; it is not the native acceptance mode.

## Reproduction and fallback

```bash
bash scripts/run_sim.sh native controller_mode:=omni map:=/absolute/game.yaml \
  self_filter_profile:=/absolute/game.self_filter.yaml self_filter_required:=true

# Original forward-only global path follower; same native scan and safety layer.
bash scripts/run_sim.sh native controller_mode:=forward map:=/absolute/game.yaml \
  self_filter_profile:=/absolute/game.self_filter.yaml self_filter_required:=true

# Both COMPLETE tasks, both videos and a common measured-odometry comparison.
bash scripts/compare_navigation.sh /workspace/evidence/NEW_COMPARISON \
  /workspace/evidence/cad_mapping05/game.yaml \
  /workspace/evidence/cad_mapping05/game.self_filter.yaml
```

Disabling lateral motion at launch selects the original controller, rather than
leaving an Omni controller repeatedly requesting commands the supervisor rejects.
An explicit custom `params_file` takes precedence and must match the hardware
and supervisor limits. Hardware navigation uses the same `controller_mode`
argument on `jar_navigation navigation.launch.py`. `setup_pi.sh` installs the
MPPI dependency. The supplied 1000 x 40 sampling budget must be profiled on the
target Pi before choosing its real control rate; simulation does not benchmark
Pi CPU latency or certify unobserved physical obstacles.

## Comparison definition

`compare_motion.py` accepts only complete successful evaluations and rejects
different measured map/profile hashes or gaps over 0.5 seconds in the odometry
trace. A rotation episode has measured speed below 0.03 m/s, yaw rate at least
0.15 rad/s, active duration at least 0.4 s and cumulative turn at least 15 degrees.
Gaps up to 0.4 s are merged. Total absolute yaw change, path length and measured
reverse/lateral durations are reported separately. Thus small heading corrections
cannot inflate the count, and moving turns remain visible in total yaw.
Rotation time sums all samples meeting the speed/yaw-rate thresholds; only the
episode count additionally applies the minimum duration and angle thresholds.

The 0.2 s trace sampling makes these discrete measurements approximate. A pair
of successful runs is a controlled comparison, not a statistical success-rate
estimate. The independent physical evaluator still requires four detached racks
inside the destination, no wall contact or transport floor touch, all required
QR confirmations, exactly one final END, and completion within 180 seconds.

Controller reference: [Nav2 Jazzy MPPI documentation](https://docs.nav2.org/jazzy/configuration_and_development/configuration_guide/controller_plugins/mppi_controller/configuring_mppic/).
