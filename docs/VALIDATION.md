# Native Omni navigation comparison (2026-10-25)

> STEP 承托中心修正已由 support_trial06 完整验证通过：127.6 秒、四架全部卸货、无碰撞触地、最终 END 一次。详见 [承托修正与结果](STEP_SUPPORT_CENTER_ZH.md)。下文为先前版本对比记录。

The default native controller now jointly optimizes forward, reverse, lateral
and angular motion with Jazzy MPPI `Omni`. The measured-map planner, learned
self-filter, loaded footprint, scan/map sweeps, QR/lift verification, AMCL release
gates and single final END remain active. A new native side/rear visibility gate
stops translation without sufficient live directional rays. See
[configuration and reproduction](OMNI_NAVIGATION.md).

Both COMPLETE recorded missions passed on the same STEP robot and immutable
`cad_mapping05` measured map/profile. The baseline was rerun rather than only
comparing an earlier video. Both delivered A, D, C, B to the same four positions.

| Measured outcome | `omni_forward01` (original RPP) | `omni_trial02` (Omni MPPI) |
| --- | ---: | ---: |
| Complete delivery time | 131.0 s | 125.8 s |
| Near-stationary rotation episodes | 13 | 8 |
| Near-stationary rotation time | 24.8 s | 17.6 s |
| Absolute yaw change, including moving turns | 34.073 rad | 26.283 rad |
| Travel distance | 15.071 m | 14.937 m |
| Measured reverse time | 2.8 s | 6.0 s |
| Measured lateral time (may overlap longitudinal) | 3.0 s | 56.4 s |
| Racks delivered / final END confirmations | 4 / 1 | 4 / 1 |
| Wall contacts / transport floor touches | 0 / 0 | 0 / 0 |
| Minimum transported leg clearance | 27.15 mm | 26.71 mm |

Time improved by **5.2 seconds (3.97%)**, rotation episodes by **5 (38.46%)**,
and total yaw by **22.86%**. The metrics use measured odometry at 0.2 s intervals,
not simulator truth. A counted episode requires speed below 0.03 m/s, yaw rate
at least 0.15 rad/s, at least 0.4 active seconds and at least 15 degrees of turn;
interruptions up to 0.4 s are merged. Smaller corrections still contribute to
the total-yaw metric. This is one complete controlled pair, not a reliability
or success-rate estimate. Pivot time saved need not equal total time saved,
because reverse/lateral limits are lower and the required final headings remain.

Raw reports: [comparison](validation/omni_comparison.json),
[baseline](validation/omni_forward01.json),
[optimized](validation/omni_trial02.json),
[release source fingerprints](validation/omni_release_sources.json).

![Complete paths; truth is only used for offline plotting](validation/omni_route_comparison.png)

![Actual recorded final state of the optimized task](validation/omni_transport_complete.png)

Both evaluators loaded `/map` cell SHA256
`a0b151684f1627da43af50f3b22d64cbe47a515a9783fc2c2fe487951c282711`
and learned-profile byte SHA256
`7f28d93e9b2c0462fb73afef120b336faee24320dfad4bef4b72cfe0a4955ae2`.
There were 14509 / 13849 actual masked returns respectively. The actual running
controller parameters were dumped to each run's `controller_runtime.yaml`, and
`used_nav2.yaml` was compared against the released configuration. There is no
artificial rear angular crop and no mapping-stage recalibration during delivery.

Both full 1280 x 720, 10 fps H.264 videos passed full-file ffmpeg decoding on the
server and an independent local frame-by-frame OpenCV decode. Encoder exit status
was zero in both runs; no recording recovery was required.

| Video | Frames / video duration | SHA256 |
| --- | --- | --- |
| `omni_forward01/mission.mp4` | 1328 / 132.8 s | `b4a8319a438fe68e4a077b41beecbda1d733d4a9d500f477b50b44e690e173b2` |
| `omni_trial02/mission.mp4` | 1278 / 127.8 s | `55988fb84f93e1d3cebf66ed8254bf7015864cabbf7d538b5ea96423ddfb83e7` |

Video duration includes the START lead-in and the final DONE display hold; the
overlay timer continues during that hold. Benchmark time uses the recorded
START/DONE events, not the final displayed timer. Complete local runs are in the
parent materials folder under `validation/omni_forward01` and
`validation/omni_trial02`; server paths are `/workspace/evidence/` plus those
same run names. QR captures, traces, used map/profile, raw reports, runtime
parameters and video decode metadata are preserved alongside the videos.
The downloaded `validation/omni_verified_bundle.tar.gz` has SHA256
`c2339ff8192bb5213dddd57ca1879fe4068c88efaa5a238310a1413c1c276918`.

Final Jazzy build: all five packages built; **116 tests passed**. Local Windows
checks: **73 passed, 2 skipped** (ROS/POSIX-only checks). The three initial Jazzy
test failures exposed scan fixtures without angular geometry; the native fixture
now supplies a real full-circle angle increment, while the retired front120
lateral policy remains unchanged. `omni_trial01` was a deliberately cancelled,
redundant launch-selection smoke run, retained on the server and excluded from
all complete-task comparisons. Physical MS200 measurements, Pi timing and real
drive/lift acceptance remain separate hardware work.

---

# Approved STEP model: automatic measured mapping and delivery (2026-10-25)

The approved lower/upper STEP assemblies now supply the robot meshes, four driven wheels, top platform, seventeen driven moving-part surrogates, collision primitives and CAD mounting geometry. See [model details and physical limits](CAD_MODEL.md). The scissor mechanism is a kinematic surrogate, not a servo torque or closed-link stress validation.

The complete [cad_mapping05 survey](validation/cad_mapping05.json) completed all **12 checkpoints**, learned/reloaded **11 self-return range gates**, returned within the configured 25 mm / 0.025 rad start tolerance, and saved the actual laser map. Both measured and exported maps have **100% known/free coverage over the 2039 checked interior samples**. The coverage region excludes the wall border and fixed-board neighbourhoods; it is not a guarantee that every corner was observed. The 172 x 121 map has approximately 0.02 m resolution, field-axis origin (-0.2, -0.2), and preserves unknown cells with the corrected 0.196/0.65 trinary thresholds. No prior free-space pixels are copied into the output.

![Measured map and completed checkpoints](validation/cad_measured_map.png)

The [cad_transport01 delivery](validation/cad_transport01.json) loaded that exact map and learned profile and **passed in 131.000 simulation seconds**. A, D, C, B were delivered in order; the final two remained on their nearby sides. END was confirmed exactly once after all four deliveries and exit. Independent evaluation recorded **no wall contacts, no transport floor touches**, and minimum transported leg clearance **27.15 mm**. All release confidence checks passed; there were **0 wall-recovery detours and 0 QR-search retries**. This is one complete functional trial, not a statistical success-rate estimate or hardware acceptance.

![Recorded transport route; truth used only for independent evaluation](validation/cad_transport_route.png)

![Actual Gazebo ending: four racks delivered and END confirmed](validation/cad_transport_complete.png)

The evaluator's `/map` cell SHA256 exactly matches decoding the saved measured PGM: `a0b151684f1627da43af50f3b22d64cbe47a515a9783fc2c2fe487951c282711`. The loaded profile byte SHA256 is `7f28d93e9b2c0462fb73afef120b336faee24320dfad4bef4b72cfe0a4955ae2`, with 14509 actual masked returns during delivery. Covariance gates and actual physical outcome checks both remain enabled. No simulator pose topic supplies navigation or mapping control.

Both videos are retained in the parent materials folder and on the server:

| Phase | Local parent-materials path | Server path | Verified video |
| --- | --- | --- | --- |
| Mapping | `validation/cad_mapping05/mapping.mp4` | `/workspace/evidence/cad_mapping05/mapping.mp4` | 2945 frames, 294.5 s |
| Delivery | `validation/cad_transport01/mission.mp4` | `/workspace/evidence/cad_transport01/mission.mp4` | 1330 frames, 133.0 s |

Every frame of both 1280 x 720, 10 fps H.264 videos decoded successfully on the server and after local transfer. Mapping SHA256: `b89094006d2c39954abd91a81479d68f1c012b225419f3fbeca74aa243370c3f`. Delivery SHA256: `a2d7df1595152c9bbbee0aaf8e4f2a71cf9dcd5b4cb8fa869848a4199fe55c9c`. Videos include startup/ending footage and preserve simulation time; short camera gaps hold the last frame, with maximum source gap 0.3 s. The actual delivery interval is START at 0.4 s through DONE at 131.4 s.

The mapping recorder initially sent process-group SIGINT to ffmpeg, causing exit 255 despite all 2945 frames and START/DONE coverage being intact. `verify_mapping_recording.py` independently decoded every frame, checked timing and all saved bundle hashes, and recorded the recovery without changing any video bytes. Original failed-status metadata are retained as `recording.original.json` and `mapping_report.original.json`. The shutdown code now signals only the recorder, allowing it to close/drain ffmpeg stdin; a real subprocess regression test confirms exit 0 and preservation of all test frames. Delivery's encoder exited normally with code 0.

In this mapping run, `survey.json` and the original `mapping_report.json` field `start_pose_map` refer to the raw SLAM frame; the saved map uses the surveyed field axes as recorded in `frames.yaml`. The release clarifies exported metadata: `slam_start_pose` is raw SLAM, `start_pose_map` is the saved-field start, and `final_pose_map` is the estimated returned pose. Use the saved-map frame for task coordinates.

## Defects found and retained diagnostics

`cad_mapping03` stopped safely during the first survey row after scan-matching/odometry disagreement rotated the map. `cad_mapping04` used odometry-only mapping diagnostically and also stopped: it demonstrated that scan matching was not the underlying cause. Both failed logs/maps/videos remain on the server. The final run restores normal scan matching and loop closing.

![Failed diagnostic map before correcting wheel contacts](validation/cad_mapping_failed04.png)

[Independent contact tests](validation/cad_drive_contact_audit.json) measured a 5% yaw discrepancy with the old wide wheel cylinder contact. Sphere contacts removed that discrepancy but expanded the lateral collision envelope; an ellipsoid experiment gave an undesirable response. The selected 1 mm cylinder roller-contact patches plus effective contact spacing preserve the CAD envelope and reduce the six-second endpoint discrepancy to approximately 0.003 rad, near the timestamp sampling offset. Truth poses are used only in this independent diagnostic. The nominal ESP32 axle spacing is updated to 165 mm; actual hardware wheel/servo calibration remains required.

The mapping learner now runs before a SLAM reset, avoiding reuse of pre-calibration self-return artifacts. Automated mapping has a dedicated protected command source; every command needs fresh scan/odom/map/TF and a complete footprint sweep. Simulation wall-time watchdogs tolerate slow rendering while ROS-stamp freshness remains checked. The output writer preserves unknown cells on map_server reload, and delivery acceptance verifies both the loaded map cell hash and self-filter file hash.

Five Jazzy packages built successfully. **111 Jazzy tests passed**, including actual ffmpeg shutdown, CAD/TF consistency, all CAD bridge/controller interfaces, wheel contact geometry, blocked routes, self-return profiles and map export. Local Windows checks passed 68 tests; the two skipped modules need Jazzy or POSIX ffmpeg. No physical hardware acceptance is claimed.

Reproduce the complete two-stage workflow with `bash scripts/validate_cad_pipeline.sh /workspace/evidence/NEW_CAD_PIPELINE`. Output directories must be new. The live server entry remains `/root/autodl-tmp/jar-jazzy/enter`; the final source is on `feat/cad-measured-map-mission`.

# Automatic prior-guided mapping — offline checks (2026-10-21)

The new `scripts/auto_map.sh` / `auto_map.py` entry point launches mapping, learns the body-return profile, surveys the field, checks measured coverage, returns to start and exports an aligned measured map bundle. See [usage and boundaries](AUTO_MAPPING.md).

Local regression run: **65 passed, 1 skipped**. The skipped module needs `rclpy` / Jazzy, which is absent on this Windows host. New checks include frame alignment, unknown preservation, PGM row order, all survey legs in a planar kinematic closed loop, fixed-pillar clearance, thin measured obstacles, corner grazing, complete blockage and output overwrite protection. This is not Gazebo, SLAM sensor, ROS graph, map-server reload or hardware acceptance. The server remains shut down, so no new complete simulation video or measured automatic-map success is claimed. Prior mission recordings below belong to the previously validated code.

# Nearby final drop slots

The final two inner slots are swapped: C now goes to `(2.37, 1.45)` and B to `(2.37, 0.55)`. The first two deliveries remain A then D to the existing outer slots. Scheduling now includes both empty and loaded travel plus estimated heading changes; empty-only scoring would reorder the last pickups and undo the benefit of swapping the slots. Nav2 still determines feasible paths and the same collision, localization and physical acceptance gates apply.

The complete recorded [nearby_drop02 trial](validation/nearby_drop02.json) **passed in 130.572 s**, versus 137.480 s for the previous direct-drop version: **6.908 s (5.0%) faster**. A, D, C, B were delivered in that order to the intended four slots, with no recorded wall contact or transport floor touch; END was scanned once after all four deliveries. This successful run recorded 0 bounded QR-search events. This is one full functional trial, not a statistical reliability estimate.

Sampled Gazebo ground-truth trajectories estimate total travel at 15.98 m before and 15.01 m after. The last two loaded legs decrease from 2.41 m to 1.27 m. Distances are polyline estimates from the recorded samples, not exact continuous path integrals. Ground truth is used only for this independent evaluation, never for navigation.

![Before and after recorded routes](validation/nearby_trajectory.png)

Five Jazzy packages built; **86 tests passed**, including blocked pickup dependencies, near-side final assignment, turn cost and invalid cost configuration. The complete video is `/workspace/evidence/nearby_drop02/mission.mp4` on the server and `validation/nearby_drop02/mission.mp4` in the local parent materials directory. All 1333 frames decoded successfully; duration 133.3 s includes the retained ending. SHA256: `c42daf923629b483184dd9e2b2fd8b0f8868e3942e6b4417a7df5266b3e4ffc8`. Raw reports, QR captures and motion trace are retained beside the video. Earlier recordings and branches are preserved. Hardware validation remains outstanding.

`nearby_drop01` failed at C QR reacquisition after visual alignment (83.480 s, two delivered). The tag was visible but fresh decoding did not resume while stationary; native mode previously stopped without a search. Native mode now retries at +/-0.03 rad with bounded dwell and still requires a fresh matching QR and the same docking geometry checks. After a visual alignment move it uses the configured short reacquisition timeout before searching. The failed run and video are retained separately; see [failure evidence](validation/nearby_drop01.json).

The sections below describe earlier revisions and their evidence.

# Direct map / AMCL unloading validation

Native missions now navigate directly to each drop slot. Only excessive AMCL uncertainty requests a visit to the surveyed wall; a stale stationary estimate first requests a fresh laser update. No per-delivery END decoding occurs. The final END scan remains after all four deliveries and exits.

| Direct-drop trial | ROS simulation time | Delivered | Wall recoveries | END confirmations |
| --- | ---: | ---: | ---: | ---: |
| [direct_drop01](validation/direct_drop01.json) | 137.990 s | 4/4 | 0 | 1 |
| [direct_drop02](validation/direct_drop02.json) | 137.480 s | 4/4 | 0 | 1 |

The final `direct_drop02` run completed in **137.480 s**, compared with 165.082 s for `revision_native04`: **27.602 s (16.7%) less time**. Speed limits, map, rack layout, learned self-return profile, loaded footprint and independent physical acceptance checks are unchanged. Both direct trials used A, D, C, B. Trial 01 tested the initial optimization; trial 02 includes the final post-AMCL-update release-pose check. These two trials are functional evidence, not a statistical success-rate claim.

Each run recorded eight passing confidence checks (before transport and before release for each rack), four direct slot goals, zero staging/wall-recovery visits, all four physical deliveries, and one END scan at the end. No wall contacts or transport floor touches were recorded. The existing mapping-produced profile was loaded and its SHA matched the expected input. Raw reports and the complete mission event trace are in the linked JSON files.

The final recording is `/workspace/evidence/direct_drop02/mission.mp4` on the server and `validation/direct_drop02/mission.mp4` in the parent materials directory locally. The local directory also contains raw logs, QR screenshots, motion trace and validation records. All **1406 frames** decoded at 1280 x 720 / 10 fps; video duration is 140.6 s including the retained ending. Video SHA256: `94edbc1db96af3cedda1e9853dff857c50859caf7a3707ee8ac78ccedb4ab33a`. Trial 01's complete video is retained separately. Videos are local/server artifacts, not Git blobs.

Five Jazzy packages built and **80 tests passed**. New tests cover correlated position uncertainty, yaw uncertainty, invalid/stale/future data, stationary AMCL refresh, conditional wall recovery, failed recovery, disabled wall fallback and pose shifts after a localization refresh. Wall recovery was exercised in unit tests; these healthy full missions did not naturally trigger it. Hardware has not been retested. Thresholds are configurable estimates of uncertainty, not guarantees of actual position accuracy; see [deployment instructions](DEPLOYMENT.md).

The following section records the previous staging-based baseline and mapping evidence; its final-video references refer to that earlier revision.

# Earlier native-scan self-occlusion validation

The user narrowed the task to **real chassis/lift/support self-occlusion**, removing the artificially restricted front120 scenario. The current `native` entry retains the sensor's raw angular range and filters only learned near-body returns, plus the existing geometric body/load filter. Internally it uses the historical `full` navigation profile; this name does **not** mean unobstructed 360-degree visibility.

The upper-left START pillar faces the lower-right robot at about 45 degrees. END decoding stays disabled until all four deliveries and exits have completed, then END is confirmed once. All missions use real camera decoding and retain actual model self-shadows.

| Native-view evidence | Result | ROS simulation time | Delivered | END confirmations |
| --- | --- | ---: | ---: | ---: |
| [revision_full01](validation/revision_full01.json) | FAIL | 46.438 s | 1/4 | 0 |
| [revision_full02](validation/revision_full02.json) | PASS | 164.372 s | 4/4 | 1 |
| [revision_full03](validation/revision_full03.json) | PASS | 164.770 s | 4/4 | 1 |
| [revision_native04](validation/revision_native04.json) | PASS | 165.082 s | 4/4 | 1 |

The final run recorded 63,080 masked self-return measurements, a minimum transport clearance of 28.10 mm, and no wall/floor violations. All 1,680 video frames decoded successfully (168.0 s including the retained ending). Video SHA256: `1d80264dc233237c34fadb1e6f314f4a8368ef2e10cc4f6cb90a5a9c565cc67b`.

![Final native-view trajectory and localization](validation/native_trajectory.png)

`full01` failed after delivering A: greedy nearest-rack selection attempted B while D occupied its approach corridor. The scheduler now checks all remaining docking corridors before comparing travel distance; corrected trials used A, D, C, B. `full02` and `full03` passed with the revised START / END / learned filter. `native04` adds the final autonomous map-sweep checks for lateral/backward motion and in-place turns, including in native view, and records the final workflow. The native simulation uses the existing 0.28 m/s navigation speed; there was no native-mode speed increase between these trials. These few trials are not a statistical reliability estimate.

Every PASS requires all rack corners inside the destination, four racks detached/resting after release, transport clearance above 5 mm, no recorded wall-envelope contact or floor dragging, correct rack QRs, exactly one END **after** all four physical deliveries, and <=180 seconds from the first START camera observation. Recorded trials also require complete START-to-DONE coverage. Video frames are actual Gazebo overview and robot-camera images, H.264, 1280x720, 10 fps at 1x ROS time. Missing camera intervals repeat the previous frame without shortening time; gaps are in `recording.json`. The final seconds after DONE are retained, so video duration and its continuing clock exceed the completion time.

## Mapping-stage learning and task reuse

[Mapping run 02](validation/revision_map02.json) saved/reloaded a 177 x 176 map at 0.02 m/cell (5,740 free, 269 occupied cells). It rotated 12.60 rad and translated about 0.184 m. The mapping-only learner accepted 40 distinct poses, 24 heading bins and 37 fixed near-return bins. The map bundle contains an identical copy of the learned YAML. This validates calibration and SLAM saving/reloading, not a complete field survey.

Profile SHA256: `6c102f3b1b00659762db961bef45c6cd4054460653d2f91f306e3ced93048995`.

The final task loads that mapping-produced file from `/workspace/maps/sim_body.self_filter.yaml`, records the loaded SHA and actual filtering count, and requires a match with the input file. Each new recorded trial preserves `reused.self_filter.yaml`. No task-stage learner runs. The [simulation calibration file](validation/simulation.self_filter.yaml) is evidence, not a physical-robot default.

The simulated rear lift-guide self-return occupies 167–193 degrees. Other learned bins are 81–84, 155, 205 and 276–279 degrees (four supports). Gates are angle **and range** intervals: farther visible returns at the same angle remain available. NaN represents missing visibility, not free space. Filtering cannot recover what is behind the lift. Actual geometry and mounting require calibration on the robot, and a saved map cannot detect a new obstacle appearing in a self-shadow.

![Learned near-body range gates](validation/self_filter.png)

## Reproduction and complete video

Inside `/root/autodl-tmp/jar-jazzy/enter`:

```bash
cd /workspace/JackandRos_Slam
source /opt/ros/jazzy/setup.bash
source ros2_ws/install/setup.bash
python3 scripts/validate_mapping.py --output /workspace/evidence/NEW_MAP
python3 scripts/validate_sim.py --mode native --record --self-filter-profile /workspace/evidence/NEW_MAP/measured.self_filter.yaml --output /workspace/evidence/NEW_NATIVE
```

Use unused output names. The final recording is `/workspace/evidence/revision_native04/mission.mp4`. Its local copy, raw reports, camera captures, logs, trace and frame-by-frame decode check are in the parent materials directory under `validation/revision_native04`. Earlier corrected native recordings are retained as `revision_full02` and `revision_full03`.

Environment: isolated Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, software rendering on the supplied x86_64 server. Five ament packages build, **58 Jazzy tests pass**, and SDF validation reports Valid. Tests include profile persistence/corruption, scheduling geometry, camera decoding, END gating and map checks behind self-shadows. Earlier unchanged ESP32-S3 and MS200 build evidence is in the [historical report](VALIDATION_BASELINE.md).

The mission uses the generated static field map (walls plus fixed QR pillars); the **actual learned self-filter** comes from the separate SLAM run. A physical SLAM map needs surveyed mission coordinates in its own frame. Ground truth is reserved for simulated contact constraints and independent evaluation, not navigation. Simulation passes do not certify real camera/motor/lift calibration, Pi timing or zero bugs. See [deployment instructions](DEPLOYMENT.md).

## Historical and cancelled scenarios

`revision_front01` was a failed old-scope front120 trial; [revision_front02](validation/revision_front02.json) passed at 176.978 s. `revision_front03` was [deliberately interrupted after the user's scope change](validation/revision_front03_cancelled.json); it is not counted as a completed acceptance trial. The earlier original-start/per-delivery-END records are historical only. No further artificial-front120 acceptance is required by the current task.
