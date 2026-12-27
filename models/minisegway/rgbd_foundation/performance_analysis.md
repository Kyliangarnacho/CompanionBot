# Measured RGB-D source/perception performance

This supporting note reads preserved raw runs only. The canonical report remains `final_report.md`. No simulation or tuning is performed by `tools/verification/analyze_rgbd_performance.py` or `evaluate_rgbd_posthoc.py`.

## Measurement boundaries

All complete comparison runs use the same 12 s Bookstore balance scenario, two actor instances and fixed physics/control. RGB-D ON runs use 640×480 RGB + `32FC1` aligned depth, original detector/tracker and C++ shadow geometry; OFF retains identical actors/plant/camera while disabling rendering and omitting perception consumer processes. CPU/RSS differences therefore measure the complete added perception/diagnostic workload, not rendering in isolation. Current 8 Hz is an explicit sensor-profile adjustment after the initial 15 Hz paired render measured median 91 ms / P95 152 ms. Original evidence and the unchanged 200 ms deadline remain.

`analysis.json` uses each run's **captured camera snapshot**, not the mutable current config. Effective source Hz is count / completed source duration. Host-span Hz is separately available and excludes endpoints by `(N-1)/elapsed`. Available/valid-position frames use unique epoch/sequence. Failure and watchdog messages are counted separately and are not valid perception updates.

Two boundary `perf_counter` reads were added only to explicitly enabled RGB-D diagnostics: after the original host-pacing logic on the first and final physics callbacks. `rgbd_physics_timing.json` gives exact first/last source and host times, excluding model loading/shutdown. There is no per-tick host sampling or default baseline timing log. The test proves two reads for the ten-tick diagnostic fixture and zero extra reads when disabled. RTF is paced throughput, not unpaced capacity or MCU WCET.

Source age is measured at geometry publication against ROS simulation time. Wall age is independently computed at the actual typed recorder, only when received/arrival host domains and boot clock IDs match. Wall age includes render, detector, ROS/geometry and recorder delivery; no simulation/host timestamp subtraction is used. Both P50/P95/P99 distributions and all >200 ms samples are retained. Missing clocks are unavailable, not zero.

## Complete runs

Raw root: `results/session_20261026/`. Statistics below use all process-tree samples, including diagnostic consumers/export. CPU 100% is one logical core. Summed RSS can double-count shared pages; sampled process CPU deltas omit startup/exit tails.

| Run | Render pairs/source s | Valid-position frames/source s | Available wall age P50/P95/P99 ms | All-message wall age P95 ms | Exact physics RTF | Tree CPU % | Peak sum RSS MiB |
|---|---:|---:|---|---:|---:|---:|---:|
| `bookstore_attempt2` initial 15 Hz | 9.917 | 2.583 | 178 / 237 / 261 | 292 | unavailable (no full boundary timing) | 270 | 1884 |
| `bookstore_8hz_default` | 7.917 | 2.000 | 119 / 129 / 132 | 276 | 0.9248 | 239 | 1882 |
| `bookstore_8hz_shm1` | 7.917 | 2.917 | 130 / 145 / 149 | 267 | 0.9562 | 263 | 2036 |
| `bookstore_8hz_shm_repeat` fresh domain | 8.000 | 3.333 | 127 / 147 / 182 | 214 | 0.9699 | 247 | 2043 |
| `bookstore_render_off` | disabled | unavailable | unavailable | unavailable | 0.9910 | 81 | 976 |

The initial 15 Hz run emitted 55 available arrays, including **11** delivered above 200 ms; it predates the final host-age gate and remains a failure/diagnostic result. All 37/63/66 available arrays in the three complete 8 Hz runs arrived within 200 ms. This does not turn rejected/expired frames into success: the full distributions retain their startup, timeout and missing-data tails. Valid position frame Hz remains considerably below configured sensor Hz because occlusion/boundary/depth/age rejections are preserved.

DDS probe counts: initial 15 Hz color/depth 110/46 for 119 published pairs; 8 Hz default 88/26 for 95; shared-memory profile 95/95 for 95; fresh-domain repeat 93/93 for 93 published (96 rendered). Standard ROS Image encoding and geometry are unchanged. Probe count coverage alone is not epoch/sequence pairing proof; exact-source metadata/detection/geometry checks provide that separate evidence.

Each complete run passes the **existing** `verify_spatial_foundation.control_gates`. Entire persisted frozen-control histories have exactly the same canonical JSON SHA256 for initial 15 Hz, 8 Hz default, shared-memory run, fresh repeat and render-OFF. No plant, gains, control period, limits or acceptance tolerance was adjusted. Relative to OFF, paced RTF is lower by 6.68%, 3.51%, and 2.13% for the three 8 Hz runs respectively. These measurements do **not** establish a whole-system speedup.

## Bounded copy/render overhead and tails

For shared-memory run / fresh repeat, snapshot-copy wall P95 is 25.6 / 53.5 μs and thread CPU P95 23.2 / 27.8 μs. Maximum copy wall duration is 0.425 / **4.569 ms**; host scheduling/lock/GIL tail effects remain visible. These finite workstation measurements show the physics thread does not wait for complete 80–150 ms renders, but cannot certify a 2 ms hard real-time deadline. Renderer pair P95 is 118.9 / 110.6 ms; asynchronous queue-age P95 is 4.0 / 34.2 ms. Post-hoc surface export P95 is 25.4 / 26.3 ms, separately recorded and included in process resource costs.

All capture attempts, latest-snapshot supersession, pending shutdown state, publisher latest-slot supersession, detector counters and rejected observation reasons are present in each `analysis.json`. This explicitly distinguishes sensor production, DDS receipt, detector throughput and useful spatial observations.

## Failed repeat remains separate

`bookstore_8hz_shm2` stops at reported control horizon 1.046 s after `spatial_state` reports `sequence_time_reversal_or_gap`. It has 52 state publications and no complete frozen-run result or final timing endpoint. Its `analysis.json` labels the denominator as an observed partial control horizon and returns unavailable for complete RTF/control results. It is **excluded** from complete OFF/ON comparisons; its nine RGB-D pairs and startup resource samples are not pooled into successful 12 s statistics. The fresh-domain success does not prove the intermittent startup failure resolved or establish long-term startup reliability.

## Independent 8 Hz geometry evidence

`bookstore_8hz_shm1/posthoc_evaluation/`: 43 valid positions, 8 two-person frames, both independent actor instances. Actor-origin XY offset RMSE 0.04055 m is diagnostic surface-to-origin bias. Two strictly source-matched posed-skin samples yield nearest-surface distance RMSE 0.03265 m and anchor-ray optical-Z discrepancy RMSE 0.05587 m.

`bookstore_8hz_shm_repeat/posthoc_evaluation/`: 52 valid positions and 12 two-person frames. Origin XY offset RMSE 0.03980 m; four source-matched skin samples yield nearest-surface RMSE 0.03090 m and anchor-ray optical-Z discrepancy RMSE 0.04664 m.

The surface sample counts are small. ROI median support, projection, pitch/TF estimation and association all affect those discrepancies; they are not an accuracy certificate, body-centre estimate or real D435 result. Each directory includes exact-source JSONL, failures/exclusions, actual RGB/depth contact sheets with original detector boxes, and independent GT plots. Nothing flows back to runtime or motion.

## Tools and regression checks

- `tools/verification/analyze_rgbd_performance.py --run RUN...` writes independent `analysis.json`, refuses overwriting existing analysis, reports clock coverage/missing input, and can write OFF/ON comparison JSON.
- `rgbd_performance_comparison_final.json` includes all preserved initial, default, profile, failed-prefix, OFF and fresh-repeat runs; failed prefixes are not full-run comparison samples.
- `tests/test_rgbd_performance_analysis.py` verifies that foreign-boot timestamps stay unavailable even when a boolean claims otherwise, an interrupted 1 s prefix is never divided by the requested 12 s duration, and missing control/resource evidence cannot become PASS. Result: 1 passed.
- `tests/test_rgbd_sensor.py::test_rgbd_physics_rtf_uses_two_boundary_reads_and_no_default_sampling` verifies boundary timing without introducing a per-tick profiler. Result: 1 passed.

No further rendering, benchmark iteration, new hardware or alternative algorithm was started by these offline analyses. D435, Pi 5, sustained-run and robust startup verification remain open.
