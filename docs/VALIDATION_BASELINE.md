# Validation record

The following independent mission trials passed on the supplied server. Both profiles used lateral motion enabled; front120 lateral speed was 0.12 m/s.

| Evidence | Mode | ROS simulation time | Wall runtime | Racks delivered | Minimum transport clearance |
| --- | --- | ---: | ---: | ---: | ---: |
| [full25](validation/full25.json) | full | 155.262 s | 499.1 s | 4/4 | 27.7 mm |
| [front18](validation/front18.json) | front120 | 173.952 s | 558.9 s | 4/4 | 27.8 mm |
| [front19](validation/front19.json) | front120 | 173.370 s | 565.1 s | 4/4 | 27.8 mm |
| [video_full_final](validation/video_full_final.json) | full | 155.362 s | 650.8 s | 4/4 | 27.8 mm |
| [video_front120_verified](validation/video_front120_verified.json) | front120 | 169.890 s | 357.2 s | 4/4 | 27.7 mm |

All four rack QR codes and END were confirmed, all rack corners ended inside the destination, every rack was detached, and no wall-envelope crossing or transported rack floor touch was recorded. The 180-second limit is simulation time.

![Recorded trajectories](validation/trajectories.png)

Environment: isolated Ubuntu 24.04, ROS 2 Jazzy, Gazebo Harmonic 8.15.0, Python 3.12.3 on the supplied x86_64 server. Simulation uses software rendering, so wall runtime is longer than ROS simulation time.

Build and component checks:

- Five ament packages build with `colcon build --symlink-install`. Standalone SDF validation reports `Valid` with `SDF_PATH` set to the model directory; Gazebo-specific frame tags produce expected schema-extension warnings.
- 43 regression tests pass in Jazzy. They cover real QR decoding, shadowed camera images, stale observations, command ownership/limits, loaded geometry, map origin handling, required lift feedback and AMCL restoration.
- SLAM mapping04: saved and reloaded a 159 x 112 map at 0.02 m/cell, with 11,027 free cells and 541 occupied cells after measured rotation and translation. This tests the mapping pipeline, not a complete empty-field survey.
- MS200 driver at commit `4d1751375857857ae674f3826518b8c06e81c905` builds in Jazzy after C++17 and parser-return fixes. This is an x86_64 build, not a test of the physical scanner or Pi ARM build.
- ESP32-S3 firmware cross-compiles for the actual S3 toolchain: RAM 50,996 bytes, flash 376,357 bytes. Firmware binary SHA256: `ec5bf7a1e580ff24cf599c8d3ca2f2fdd01842480e67421ea20ff3da917bfecf`. It has not been flashed or tested on the robot.

Raw evidence is retained under `/workspace/evidence` inside the server environment. Each simulation directory contains controller events, independent physical results, camera captures, motion traces and launch logs. Failed trials are retained and are not counted as passes.

The controller uses camera images, lidar, wheel odometry and AMCL/TF. Ground truth is used only by the simulation contact adapter and independent evaluator. The navigation trials use the saved, generated wall map; SLAM save/reload is validated separately, not presented as a surveyed physical map. A passing simulated mission does not validate motor polarity, wheel slip, servo support, real camera calibration, newly appearing obstacles in the blind sector, or completion within 180 real seconds on the Pi.


## Complete simulation videos

Both final recorded trials independently pass the four-rack physical checks. Each `mission.mp4` contains actual Gazebo overview and robot-camera images, from before START through DONE, with mission state, latest QR code, measured lift travel and delivery count. Playback is 1x ROS simulation time, H.264, 1280x720 at 10 fps. The camera feed can have short gaps; the video repeats the last frame to preserve elapsed time, and the largest gap is recorded in the evidence JSON.

Inside the server environment:

- Full lidar: `/workspace/evidence/video_full_final/mission.mp4`
- Front 120 degrees: `/workspace/evidence/video_front120_verified/mission.mp4`

Local copies are in the parent materials directory, `validation/video_full_final/mission.mp4` and `validation/video_front120_verified/mission.mp4`. Every frame of both downloaded MP4 files was decoded successfully; frame count, dimensions, fps and SHA256 are retained in each `video_check.json` and the linked report above. The earlier `video_full` / `video_front120` directories are deliberately stopped recording checks, not complete mission passes.

The earlier [video_front120_final](validation/video_front120_timeout.json) recording reached all four detached drop positions without wall/floor violations, but hit 180 seconds during the last exit and is correctly marked FAILED. Repeated empty-view QR searches exposed insufficient timing margin. `qr_search_timeout_s` now makes each view's acquisition dwell configurable; the validated 10-Hz simulation and supplied hardware camera profile use 1.0 s, retaining three-frame decoding, exact target checks and the 0.2 s fresh-image gate. Real exposure/focus and acquisition cadence must be verified; slower acquisition needs a larger dwell within the same game deadline. The verified front120 video above was run from START after this change. Full-mode acquisition behavior is unchanged from its recorded passing run.
