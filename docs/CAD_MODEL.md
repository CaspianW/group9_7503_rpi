# Approved STEP robot model

The current model uses the user-approved `robot_lowered.STEP` and `robot_raised.STEP`, exported from SolidWorks 2022 as AP214 in millimetres. Each contains 52 solids. The earlier vertical-column illustration is retained only as `model_before_cad.sdf` for provenance; runtime loads the new `model.sdf`.

The CAD lower-state bounds are approximately 285.29 × 250.53 × 176.89 mm; the upper-state overall height is 253.51 mm. CAD Y is vertical. Mesh conversion is:

```
base.x = (CAD.X - 156.89) / 1000
base.y = -(CAD.Z - 137.74) / 1000
base.z = (CAD.Y - 100.1162) / 1000
```

The camera end is +X; +Y is left; +Z is up. The safety footprint retains a conservative 285 × 256 mm chassis envelope with additional collision-check margin. The small camera projection beyond that rectangle is within the supervisor's 8 mm margin.

## Joints and collision model

The four wheel joints use CAD-derived front/rear spacing of 165 mm. Their visuals are the original STEP meshes. The floor-contact surrogate uses 1 mm wide cylindrical patches with radius 32.5 mm and diagonal anisotropic friction. Effective roller contact separation is 225 mm, while wheel-link centre separation is 226 mm.

The old 20 mm cylinder patches caused roughly 5% angular wheel-odometry error in the independent six-second turn test. A spherical patch removed that error but extended the collision envelope laterally beyond the CAD. An ellipsoid experiment did not reproduce the desired yaw response. The thin patches retain a narrow collision envelope and, with the effective contact spacing, reduce the measured endpoint difference to about 0.003 rad, near the sensor sampling offset. Test data are independent evaluations; no simulator truth topic is used by mapping or mission navigation.

`lift_joint` drives the STEP platform through a nominal 100.06 mm vertical range. Seventeen other moving CAD solids use driven translation/rotation chains fitted to their lower/upper positions. This is a kinematic mechanism surrogate: it does not solve a closed-loop gear/scissor linkage or validate servo torque, backlash, load capacity or link stress. The gear visual itself remains fixed. Link inertias and masses are simulation assumptions rather than a measured CAD mass model.

The base has collision boxes for its decks, columns, electronics and fixed mounting structures. The wheels have their contact patches; the platform has its measured bounding collision box and supports the cargo physically. Fine moving bars are visual geometry within the body/platform swept envelope rather than separate contact meshes. The mission's chassis/payload sweep checks remain active throughout transport.

## Sensor configuration

| Sensor | Base X / Y / Z (m) | Orientation |
| --- | --- | --- |
| LiDAR optical plane | 0.10819 / -0.0049 / 0.094 | level, forward +X |
| Camera optical origin | 0.1476 / -0.005 / 0.1219 | pitch -0.12 rad |

Mounting translations are taken from the CAD arrangement. The LiDAR optical plane within the supplied sensor solid and the camera viewing pitch remain configurable optical assumptions, requiring physical measurement on the real robot. The LiDAR is between the two decks, so its self-shadow differs from the previous high-mounted model. Geometry, static TF, supervisor mounting parameters and mapping calibration must agree; cross-checks are in `tests/test_cad_model.py`.

The learner uses the native scan, with no artificial 120-degree crop. It saves narrow angle-and-range gates during empty mapping; the supervisor requires/replays that same file during delivery. A separate payload envelope handles carried rack returns. NaN masks remain unknown and cannot reveal space behind supports.

The simulation contact lift setting is 66/90 of the stroke, near the 224.5 mm underside of the rack plate. Attachment still checks fresh measured lift position and robot/rack relative offsets. Lift feedback is measured joint position in Gazebo; cloud results do not verify the real MG996 mechanism.

## Reproduction

`scripts/build_cad_model.py` regenerates the SDF, moving-part targets and bridge entries from the committed metre meshes. It requires VTK, NumPy and PyYAML only at generation time; these are not Raspberry Pi runtime requirements. `jar_gazebo/setup.py` installs nested mesh directories. The two endpoint mesh sets and original CAD bounding measurements are under `models/jar_robot/meshes/cad/`.

For the physical robot, pass measured `laser_x/y/z/yaw` consistently to bringup and SLAM; the one-command mapper forwards its configuration to both. Configure the mission's camera X/Y offsets, lens calibration, servo endpoints and rack positions for the real installation. Do not reuse the simulated self-filter file on hardware.
