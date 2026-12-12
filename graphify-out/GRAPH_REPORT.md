# Graph Report - autonomous-car-lab-webots  (2026-12-11)

## Corpus Check
- Corpus is ~12,697 words - fits in a single context window. You may not need a graph.

## Summary
- 186 nodes · 353 edges · 12 communities (8 shown, 4 thin omitted)
- Extraction: 94% EXTRACTED · 6% INFERRED · 0% AMBIGUOUS · INFERRED: 20 edges (avg confidence: 0.84)
- Token cost: 186,831 input · 0 output

## Community Hubs (Navigation)
- Simulation Run Logs
- Controller Entry and I/O
- World Geometry Builder
- Camera Calibration and Probing
- Perception Pipeline
- Tuned Parameters and Verification
- Pure Pursuit Control
- Track Geometry
- Camera Sensor Spec
- Simulation Scenario
- Vehicle Model
- Obstacle Prop

## God Nodes (most connected - your core abstractions)
1. `main()` - 19 edges
2. `controllers/line_follower/ (driver)` - 12 edges
3. `perceive()` - 11 edges
4. `build_world()` - 9 edges
5. `Bird's-eye warp / Birdseye projection` - 9 edges
6. `command()` - 8 edges
7. `Birdseye` - 8 edges
8. `fmt()` - 8 edges
9. `Autonomous Car Lab — Webots line follower` - 8 edges
10. `Live camera mount mismatch: rendered camera view disagrees with documented/authored pose` - 8 edges

## Surprising Connections (you probably didn't know these)
- `Black Centerline (45 mm)` --semantically_similar_to--> `Camera-Rail Loop Track`  [INFERRED] [semantically similar]
  config.txt → worlds/.test_track.jpg
- `Light Gray Road Surface` --references--> `Camera-Rail Loop Track`  [INFERRED]
  config.txt → worlds/.test_track.jpg
- `Run 194353Z parameters in effect (camera, vehicle, birdseye, segmentation, fit, control)` --shares_data_with--> `Bird's-eye warp / Birdseye projection`  [INFERRED]
  logs/20261210T194353Z_test_track.path/summary.md → README.md
- `Run 194402Z parameters in effect (camera, vehicle, birdseye, segmentation, fit, control)` --shares_data_with--> `Bird's-eye warp / Birdseye projection`  [INFERRED]
  logs/20261210T194402Z_test_track.path/summary.md → README.md
- `Run 194425Z parameters in effect (camera, vehicle, birdseye, segmentation, fit, control)` --shares_data_with--> `Bird's-eye warp / Birdseye projection`  [INFERRED]
  logs/20261210T194425Z_test_track.path/summary.md → README.md

## Import Cycles
- None detected.

## Hyperedges (group relationships)
- **Live logged runs with near-zero vision confidence evidencing camera mount mismatch** — logs_20261210t194353z_test_track_path_summary_run_20261210t194353z, logs_20261210t194402z_test_track_path_summary_run_20261210t194402z, logs_20261210t194425z_test_track_path_summary_run_20261210t194425z, logs_20261210t201454z_test_track_path_summary_run_20261210t201454z, readme_camera_mount_mismatch [INFERRED 0.85]
- **Perception + control pipeline: bird's-eye warp, 3-component line model, pure pursuit, confidence-gated speed** — readme_perception_py, readme_control_py, readme_birdseye_warp, readme_three_component_line_model, readme_pure_pursuit_controller, readme_verify_perception_py [EXTRACTED 1.00]
- **line_follower controller modules** — readme_perception_py, readme_control_py, readme_track_py, readme_logger_py, readme_calibration_py, readme_params_py [EXTRACTED 1.00]

## Communities (12 total, 4 thin omitted)

### Community 0 - "Simulation Run Logs"
Cohesion: 0.09
Nodes (36): Run 194353Z ground-truth tracking: RMS cross-track error 30.3 mm, p95 62.8 mm, 0.0% beyond 100 mm, Run 194353Z parameters in effect (camera, vehicle, birdseye, segmentation, fit, control), Line follower run 20261210T194353Z (236 steps, 3.8 s sim, 0.6 m logged, 0 completed passes), Run 194353Z vision: mean confidence 0.000 (min 0.000), mean latency 15.59 ms/frame, Run 194402Z ground-truth tracking: RMS cross-track error 213.5 mm, p95 403.5 mm, 59.4% beyond 100 mm, Run 194402Z parameters in effect (camera, vehicle, birdseye, segmentation, fit, control), Line follower run 20261210T194402Z (687 steps, 11.0 s sim, 1.4 m logged, 0 completed passes), Run 194402Z vision: mean confidence 0.002 (min 0.000), mean latency 16.31 ms/frame (+28 more)

### Community 1 - "Controller Entry and I/O"
Cohesion: 0.10
Nodes (9): annotated_frame(), check_calibration(), decode_image(), main(), parse_args(), source_hash(), write_ppm(), RunLogger (+1 more)

### Community 2 - "World Geometry Builder"
Cohesion: 0.13
Nodes (21): axis_angle(), build_centreline(), build_world(), camera_rotation(), decal(), floor(), fmt(), main() (+13 more)

### Community 3 - "Camera Calibration and Probing"
Cohesion: 0.13
Nodes (7): main(), write_ppm(), _as_matrix(), describe(), measure(), _pct(), _table()

### Community 4 - "Perception Pipeline"
Cohesion: 0.16
Nodes (7): assess(), Birdseye, centre_points(), fit_path(), line_posterior(), perceive(), to_luminance()

### Community 5 - "Tuned Parameters and Verification"
Cohesion: 0.20
Nodes (8): camera_rotation(), frame_report(), main(), read_ppm(), render_scene(), run_pipeline(), steering_sign(), synthetic_suite()

### Community 6 - "Pure Pursuit Control"
Cohesion: 0.27
Nodes (5): command(), lateral_at(), lookahead(), pure_pursuit(), speed_from_confidence()

### Community 7 - "Track Geometry"
Cohesion: 0.50
Nodes (4): Black Centerline (45 mm), Light Gray Road Surface, Camera-Rail Loop Track, Hairpin Bend

## Ambiguous Edges - Review These
- `Line follower run 20261210T201454Z (184 steps, 2.9 s sim, 0.5 m logged, 0 completed passes)` → `logs/latest.txt pointer to most recent run directory`  [AMBIGUOUS]
  logs/latest.txt · relation: conceptually_related_to

## Knowledge Gaps
- **12 isolated node(s):** `Black Centerline (45 mm)`, `Light Gray Road Surface`, `Line Following Scenario`, `Camera 640x480 RGB`, `Hairpin Bend` (+7 more)
  These have ≤1 connection - possible missing edges or undocumented components. (Counts symbols only; 59 node(s) total have ≤1 connection when file, concept and rationale nodes are included.)
- **4 thin communities (<3 nodes) omitted from report** — run `graphify query` to explore isolated nodes.

## Suggested Questions
_Questions this graph is uniquely positioned to answer:_

- **Why does `main()` connect `Controller Entry and I/O` to `Camera Calibration and Probing`, `Perception Pipeline`, `Pure Pursuit Control`?**
  _High betweenness centrality (0.081) - this node is a cross-community bridge._
- **Are the 5 inferred relationships involving `main()` (e.g. with `.close()` and `.frame_dir()`) actually correct?**
  _`main()` has 5 INFERRED edges - model-reasoned connections that need verification._
- **What connects `Black Centerline (45 mm)`, `Light Gray Road Surface`, `Line Following Scenario` to the rest of the system?**
  _12 weakly-connected nodes found - possible documentation gaps or missing edges._
- **Should `Simulation Run Logs` be split into smaller, more focused modules?**
  _Cohesion score 0.08658536585365853 - nodes in this community are weakly interconnected._
- **Why does `Birdseye` connect `Perception Pipeline` to `Controller Entry and I/O`, `Tuned Parameters and Verification`?**
  _High betweenness centrality (0.027) - this node is a cross-community bridge._
- **Should `Controller Entry and I/O` be split into smaller, more focused modules?**
  _Cohesion score 0.0967741935483871 - nodes in this community are weakly interconnected._

### Low-confidence Hints
_AMBIGUOUS edges — the extractor was unsure. Verify before acting on these._

- **What is the exact relationship between `Line follower run 20261210T201454Z (184 steps, 2.9 s sim, 0.5 m logged, 0 completed passes)` and `logs/latest.txt pointer to most recent run directory`?**
  _Edge tagged AMBIGUOUS (relation: conceptually_related_to) - confidence is low._