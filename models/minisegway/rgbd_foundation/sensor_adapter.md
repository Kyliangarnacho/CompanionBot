# RGB-D virtual sensor adapter evidence

This is a supporting technical note for the single RGB-D Foundation report. It does not grant motion authority. Device/D435 and Pi 5 have not been tested.

## Borrow / Adapt / Reject

- **Borrow:** installed MuJoCo **3.2.0** `Renderer.update_scene`, `enable_depth_rendering`, `render`, and official integration snapshots (`mjSTATE_INTEGRATION`, `mj_getState`, `mj_setState`, private `mj_forward`). Reviewed the actual installed `Renderer.render` source plus [official renderer source](https://github.com/google-deepmind/mujoco/blob/3.2.0/python/mujoco/renderer.py). Its reverse-Z unprojection already converts the GPU buffer into optical-axis **metres** and vertically flips both image modalities. Applying another buffer conversion would be wrong. Source SHA is in `results/session_20261026/sensor_upstream_versions.json`.
- **Borrow:** official [realsense-ros base node](https://github.com/realsenseai/realsense-ros/blob/ros2-master/realsense2_camera/src/base_realsense_node.cpp), specifically `initializeFormatsMaps`, `setupFilters` and `fix_depth_scale`: standard Image/CameraInfo, `rs2::align(RS2_STREAM_COLOR)`, Z16 → `16UC1`, explicit native-scale → millimetre conversion. The simulation provides registered `32FC1` metres through the **same** canonical geometry contract. No driver, stereo matching or calibration algorithm was reimplemented.
- **Adapt:** acquisition epoch/sequence and exact clock mapping are a typed metadata sidecar to standard Image/CameraInfo. A virtual sensor cannot prove a real device's synchronization, mount calibration or material/noise behaviour. Real-driver metadata and clock mapping remain required; close publication timestamps are insufficient proof.
- **Reject:** actor world coordinates as runtime detections; post-hoc geometry as AI input; second camera/world/control loop; fallback to monocular or SGBM depth; D435 accuracy/Pi 5 throughput claims from this host.

## Source and ownership

`SpatialSession` retains the existing 1 ms physics / 2 ms frozen control loop, original Bookstore preparation, LiDAR geometry and physical control. Optional `rgbd_config` creates one passive `RGBDSession`; it has no MotionAuthority, FollowController, task or actuator reference. `VisualCompanionSession` remains an independent explicitly selected Legacy research path; its `_on_update` now always passes invalid observations with reason `legacy_metric_depth_research_only`.

`RGBDSession.observe(context, sensors_valid, control_sequence)` copies a bounded `mjSTATE_INTEGRATION` state under a short condition lock. Two reused buffers exchange ownership with the rendering thread. Pending snapshots are overwritten and counted. The GL owner restores one **private** MjData, calls `mj_forward` once, updates one MjvScene once, then reads RGB and depth without changing scene/camera/state. It never advances physics. Rendering/GL, inference and DDS calls do not execute on the 500 Hz controller thread.

The initial 15 Hz schedule and measured current 8 Hz schedule are released at the next 2 ms control horizon; neither period divides 500 Hz exactly, so period jitter is at most one control period and the **actual** source acquisition time is retained. The original 15 Hz run is preserved, and its measured 91 ms median / 152 ms P95 paired render time could not sustain 66.7 ms periods. Current simulation explicitly selects 8 Hz / 125 ms, without changing the 200 ms age deadline. There is no fabricated ideal timestamp. `rgbd_render_off.json` retains identical scene/actors/camera/plant while disabling acquisition/renderer for bounded physics ablation.

`RGBDPacket` contains only sensor image arrays, epoch/sequence/time/host arrival fields, sensorized pitch validity and camera calibration. It contains no actor position, classification, track ID or robot GT. Optional `on_rgbd(packet)` is the detector input hook. RGB array is uint8 RGB; depth array float32 optical-Z metres with NaN invalid. Both arrays are read-only.

`RGBDSourcePublisher` is the existing simulation owner's low-rate ROS publisher, with a bounded latest sensor slot. Standard topics are `/companionbot/rgbd/color/image_raw`, `/companionbot/rgbd/aligned_depth_to_color/image_raw`, `/companionbot/rgbd/color/camera_info`, and typed `/companionbot/rgbd/metadata`. All headers retain the exact same acquisition stamp and optical frame. It adds no clock or TF publisher. Existing RSP derives the mount from the new camera config, and existing spatial state retains physical roll/pitch.

## Projection and validity

`rgbd_camera.json`: 640×480, current 8 Hz (initial 15 Hz evidence retained), 75° vertical FOV, square focal lengths from `height/(2*tan(fovy/2))`, `cx=319.5`, `cy=239.5` for ROS integer pixel centers. The explicit new `pixel_center_convention` avoids silently changing historical camera K. The mount is inherited from the existing onboard simulated camera; it is an exact declaration for this simulator and **not measured D435 calibration**.

Near/far clipping comes from the loaded model's `vis.map.znear/zfar × stat.extent`; no plant/world geometry is changed. Depth outside both physical clipping and declared 0.2–8 m observation range is NaN. The depth output is never actor origin distance, Euclidean ray length or GT pasted into a detection. RGB edge antialiasing and MuJoCo's segmentation-assisted depth pass can differ at silhouette pixels; inner torso support/rejection and uncertainty are necessary. Matching camera/state proves geometry registration, not perfect silhouette correspondence or real sensor occlusion behaviour.

## Independent evaluation only

With explicit `record_posthoc_truth=true`, the private restored snapshot is also exported into a separate `rgbd/truth_posthoc.jsonl` sink: exact epoch/sequence/time, camera optical world pose, chassis physical pose and actor origins. At bounded source stride 15 (nominal 1 Hz for the initial 15 Hz profile, 0.533 Hz for current 8 Hz), `surface_posthoc_*.npz` holds posed visible-asset skin vertices, and `surface_topology_posthoc.npz` holds original triangles and evaluation-only actor indices. These files are never input to simulation/perception/motion. The post-hoc export runs **after** packet admission and is timed separately; it can consume rendering-thread CPU and reduce delivered sensor Hz. Acceptance resource metrics include that diagnostic overhead.

`tools/verification/evaluate_rgbd_posthoc.py` consumes actual typed-recorder `persons.jsonl` and these independent files. It refuses source epoch/sequence/time mismatch; uses explicit supported frame transforms; pairs actor origins per-frame by Hungarian geometric assignment solely for evaluation; computes origin XY offset separately from nearest posed-skin distance and true actor-surface ray optical-Z discrepancy using upstream trimesh proximity/ray routines. A visible torso surface is not a reconstructed body centre. Neither unsigned surface proximity alone nor actor pairing certifies identity or successful handling of an occluded target. No accuracy acceptance tolerance is invented.

## Executed checks and retained failures

- Source import initially failed before installing newly added modules (`ModuleNotFoundError`); explicit source PYTHONPATH then verified code, full build/install is required before installed-path integration.
- `tests/test_rgbd_sensor.py` + original snapshot tests: **8 passed**, actual EGL/GL depth render included. Known central front surface Z=2 m, background Z=4 m, projected image marker location, near-invalid interior pixel, shapes/units, immutable source integration state, skin clone vertex preservation and explicit no-motion ownership passed. Output: `results/session_20261026/rgbd_sensor_tests.txt`.
- The first geometric fixture incorrectly assumed all red box pixels had front-plane depth; visible side faces correctly differed. Another fixture assertion used all RGB green edge pixels while depth segmentation raster coverage differs. The test now selects analytically unambiguous interior rays, without changing depth implementation or tolerances. The latter failure is retained in `rgbd_sensor_failure_fixture.txt`; it motivates the documented silhouette limitation.
- Independent analytic box evaluator: **1 passed**. A 0.09 m actor-origin offset is correctly separated from 0.01 m true surface/ray discrepancy; foreign epoch is excluded. Output: `rgbd_evaluator_tests.txt`.
- Initial 0.4 s Bookstore smoke: actual existing scene + two independent Gazebo actor instances + one 640×480 RGB/depth packet; 200 control ticks completed, seven attempted captures, five old snapshots superseded during GL startup, one pending at shutdown. This is source correctness/startup evidence, **not a throughput or perception PASS**. Output: `rgbd_bookstore_smoke.txt` and `rgbd_model_smoke/`.
- First integrated attempt failed in the newly added **post-hoc export**, because MuJoCo exposes `MjvScene.skinvert` as a flat array of 55,902 scalars. The diagnostic matrix multiplication now explicitly reshapes it to `(18,634,3)`; the runtime RGB/depth calculations were unchanged. Failure retained in `bookstore_attempt1/simulation.txt`. A new actual 0.4 s Bookstore smoke verified `(31,254,3)` triangles, two actor indices, `(18,634,3)` posed vertices, in-range face indices and clean shutdown (`rgbd_surface_smoke.txt`). Simulation rebuilt/installed successfully (`build_simulation.txt`).
- Integrated `bookstore_attempt2` independent evaluation executed: 40 valid positions, 9 frames with two valid positions, track IDs 1/2 and both separate actor instances. Origin XY offset RMSE 0.03518 m / P95 0.05247 m is **surface-to-origin diagnostic bias**. Five exact-source sparse posed-surface samples gave nearest-surface distance RMSE 0.03648 m and torso-anchor ray optical-Z discrepancy RMSE 0.05333 m / absolute P95 0.06712 m. Depth/TF/ROI association all contribute; this is not physical sensor precision. Full rejection counts remain in the summary, including depth missing, mixed boundary and overlapping detections. `bookstore_attempt2/posthoc_evaluation/` contains JSONL, summary, coordinate plot and actual RGB/depth contact sheet with exact-source original detector boxes. The run has substantial age/dropout failures and is retained as diagnostic evidence; later acceptance and corrections belong to the unified report.

The two Gazebo walking asset instances have independent routes and short-term tracks; they reuse the same mature appearance asset and do not establish permanent or real identities. Existing Cesium assets remain preserved; no new crowd model was downloaded.

## Diagnostic reproduction

After the unified workspace build/install:

```bash
source scripts/env.sh
export ROS_LOG_DIR="$PWD/models/minisegway/rgbd_foundation/results/YOUR_SESSION/ros_logs"
ros2 launch companionbot_bringup spatial_simulation.launch.py \
  world:=bookstore scenario:=balance duration_s:=12.0 \
  rgbd_config:="$PWD/models/minisegway/rgbd_foundation/config/rgbd_runtime.json" \
  record_truth:=true \
  output_dir:="$PWD/models/minisegway/rgbd_foundation/results/YOUR_SESSION/simulation"
```

This is a finite sensor diagnostic, not a second formal Demo. `retail_simulation.launch.py` also forwards the optional same `rgbd_config`; mapping/localization authority remains unchanged. Use `rgbd_render_off.json` only for ablation. Performance, real YOLO/ByteTrack results, actual typed consumers and complete old-baseline regressions belong to the unified report and their run evidence, not to the existence of this adapter.
