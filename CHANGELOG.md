# Changelog

Notable changes to this project. The format follows
[Keep a Changelog](https://keepachangelog.com/en/1.1.0/), versions follow
[Semantic Versioning](https://semver.org/). Every measurement quoted here is in
`results/` and was produced by a script in this repository.

## [Unreleased]

## [0.49.0] - 2026-12-15

### Fixed

- Pair each experiment with its own raw latency file. Previously a separate
  scenario in the baseline directory could inherit all 18,222 baseline samples.
  Legacy paths can be passed explicitly with `--raw`.
- Check sample trial IDs and reject invalid measurements. The benchmark emits
  strict JSON, includes the raw sample count and sorts each distribution once.
- Compare the README unit count to actual pytest collection, including parameter
  cases, and fail when collection fails. CI also checks the runtime lock and
  propagates collection failures during image builds.

The nine baseline trials and the six YOLO trials are unchanged. No new flights
were run for this release.

## [0.48.0] - 2026-11-26

### Changed

- **Gate-world map SITL also fails to produce a route.** g1: coverage 0.30, no
  reachable frontier, held, target error 6.24 m, 0 contacts.
- Records the full map-SITL tally: 9 early trials + h1–h5 + g1 = **15 attempts,
  0 acceptance**. Best is h2 (moved ~2.5 m, 0 contacts, clearance 1.235 m, no
  goal).

### Why

With a single forward depth camera, a 2-D occupancy grid and the current
known-free/frontier planner, the map branch cannot produce a connected route to
the goal. The gate doorway was the last scenario with a real observed free
corridor; it also yields no frontier. Further parameter changes are not evidence
of progress. The default 20/20 flight missions remain unchanged.

## [0.47.0] - 2026-11-26

### Added

- **Active yaw scan for the map branch**: initial 12 s ±80° sweep and an optional
  continuous sweep. Coverage rises to 0.72–0.80, but the reachable frontier chain
  still does not lead around the wall.
- SITL h3–h5: 0 contacts each; h4 moved to (0.03, -1.27); h5 stalled with a
  westward frontier. Target errors 5.13–5.97 m.

### Why

Scanning improves observation but not the connected known-free route. The map
branch remains experimental and cannot meet the 20-run acceptance with the
current forward-depth/2-D approach; this is recorded rather than hidden.

## [0.46.0] - 2026-11-26

### Added

- **Experimental receding-horizon map integration.** `map_planner_node.py`
  accumulates observed-free space and publishes either a known-free goal path or
  a known-free frontier path. The offboard map branch is opt-in
  (`global_map_planning`), so default missions are unchanged.
- SITL h2 moved ~2.5 m with **0 contacts** and 1.235 m clearance before losing a
  reachable frontier; target error 2.26 m. h1 held with 4.04 m error.

### Why

The frontier loop is the right direction but the single forward frame does not
observe enough connected free space; coverage collapses as the vehicle moves. This
release preserves the experiment and its failures; no map acceptance is claimed.

## [0.45.0] - 2026-11-26

### Added

- **Receding-horizon frontier selection** (`planning/frontier.py`): find
  observed-free cells adjacent to unknown space and plan a known-free path to the
  best one. Offline result: frontier at 0.69 m, path 0.69 m, total cost 5.33 m;
  final goal still only 23% corridor coverage.
- `make frontier-plan`, `docs/frontier.md`, and 3 frontier tests.

### Why

The map cannot observe a route around the wall from one frame. Instead of flying
through unknown space, the planner should move to the observed frontier and look
again. This is the algorithmic step needed before a receding-horizon SITL loop;
no flight is claimed.

## [0.44.0] - 2026-11-26

### Added

- **Corridor coverage diagnostic** (`perception/map_quality.py`): samples a
  straight start-goal corridor and reports free/blocked/unknown fractions.
- Measured the v0.43 path: **5.1% observed free** (2 free, 0 occupied, 37 unknown
  cells), so the path is geometrically clear but almost entirely unobserved.

### Why

Closing the wall gaps (v0.43) fixed one failure mode, not the core one: the route
must be observed. This release records the 5.1% path coverage and makes the
missing scan/coverage explicit; no flight is attempted.

## [0.43.0] - 2026-11-26

### Fixed

- **Sparse wall gaps are closed before planning.** `OccupancyGrid.closed_cells`
  applies a conservative 2-cell dilation; `plan_grid_path(close_radius=2)` uses
  it. The offline path is now 5.86 m with 1.414 m clearance (was 4.42 m / 0.901 m
  and crossed a one-cell sparse gap).
- Adds `--close-radius` and a closing unit test.

### Why

The SITL through-wall paths came from one-cell gaps in the sparse wall. Bridging
them before inflation makes the planner go around the wall. This is still an
offline result; the known-free gate and Phase B SITL remain open.

## [0.42.0] - 2026-11-26

### Fixed

- **Unknown space is no longer treated as free.** `OccupancyGrid` can mark sensor
  rays free, and `plan_grid_path(require_known_free=True)` blocks never-observed
  cells. The v0.40 path to 9.5 m is rejected (`goal is not observed free`), which
  explains how SITL A* found a gap through a sparse wall map.
- Adds two planner tests for known-free paths and unknown-goal rejection.

### Why

The SITL map integration failed because the planner assumed unseen cells were
free. The strict check demonstrates the bug without flying and sets the next
requirement: free-space coverage/scanning before any map SITL.

## [0.41.0] - 2026-11-26

### Changed

- **SITL map-planner integration attempted and reverted.** Nine trials produced
  an empty/incomplete wall map, paths through unseen gaps, and contacts up to
  257. The best run landed at 0.173 m with 0 contacts but clipped the wall at
  0.227 m clearance. No map-planner code is merged; no map SITL claim.
- Added `docs/map-integration.md` and `results/map_integration_trials.md` with the
  trial table and root causes.

### Why

The offline two-frame gate is not a completeness gate. At first use the wall is
only a few cells; A* finds a gap that is not there. Accumulated frames add
outliers and can make the goal "inside an inflated obstacle". The next design
needs a map-completeness gate, wall extraction and moving multi-frame updates
before another SITL attempt.

## [0.40.0] - 2026-11-26

### Added

- **Offline grid A* on the Phase A map.** `make grid-plan` builds the occupancy
  grid from the sidecar-bound avoidance frame and plans around the wall:
  **4 points, 4.42 m, 1.39 ms, 0.901 m minimum grid clearance, PASS**.
- Pure `planning/grid_planner.py` with 4 unit tests (gap, no path, blocked start,
  outside bounds).

### Why

Phase B needs a planner that is correct on the map before it is wired into ROS.
The offline result proves the grid cells are usable; it is not a SITL claim. The
next step is map-ready/replan integration and the 20-run SITL acceptance.

## [0.39.0] - 2026-11-26

### Fixed

- **Phase A closed: two recorded frames pass the map gate.** A central **60% ROI**
  removes the edge background that dominated the close avoidance frame. Search:
  320 points, 97.8% within 1 m, 61 cells, precision **0.967**. Avoidance (with
  pose sidecar, 4 m depth limit): 756 points, 99.2% within 1 m, 62 cells,
  precision **0.968**. The 1.0 m/0.80 thresholds are unchanged.
- Adds `make map-gate-avoidance` and the sidecar-bound frame evidence.

### Why

The second-pair failure was edge background, not the grid algorithm: the wall
fills the centre, while the FOV edges see open sky/ground beyond it. The ROI is
the obstacle corridor. This closes Phase A and allows the occupancy planner work
to start; no map SITL is claimed yet.

## [0.38.0] - 2026-11-26

### Fixed

- **Frame-pose binding.** The recorder now writes a JSON sidecar beside every
  saved depth frame with the pose, timestamp, nearest distance, stop event and
  image size. It also refuses to save a stop below 3.0 m, which previously let a
  landing-descent stop overwrite the wall frame.
- `make map-gate` reads the sidecar automatically; `--max-depth` is exposed.

### Why

The avoidance second-pair failure was first blamed on guessing the CSV row. The
sidecar removed that ambiguity. The second pair still fails (58.3% within 1 m,
grid precision 0.691), so Phase A remains open; this release fixes the capture
bug, not the camera/extrinsic error.

## [0.37.0] - 2026-11-13

### Fixed

- **Occupancy-grid gate now PASSES.** Raising the height floor from 2.0 to
  **2.5 m** removes the low-height sparse outliers: 143 cells, precision
  **0.825** (was 0.678), 3/3 boxes covered, start free. The 1.0 m check tolerance
  is unchanged.
- Point projection is 90.2% within 1 m, median 0.260 m; the camera-sign fix
  remains.

### Why

The far cells were low-height returns, not a tolerance problem. The height floor
is a physical filter (wall/pillars extend above 2.5 m), not a goalpost move. This
clears Phase A of the roadmap and allows the occupancy-map planner work to start;
no map SITL run is claimed in this release.

## [0.36.0] - 2026-11-13

### Added

- **Long-term roadmap** (`docs/roadmap.md`): gated phases for a clean occupancy
  grid, occupancy-map planner/SITL, dynamic obstacles, 3D/altitude reasoning,
  real sensor/hardware, and mission-level product work.
- Each phase has explicit exit criteria, risks and a stop/go gate; 5-run claims,
  threshold lowering and map SITL before the grid gate are forbidden.

### Why

The project now has a verified static baseline (gate-safe/double-safe 20/20,
target1 20/20 landings) and a failing occupancy-grid gate. A long-term plan is
needed so the next work is chosen by evidence, not by adding another demo.

## [0.35.0] - 2026-11-13

### Changed

- **The offline gate now checks occupancy cells too, and the grid fails.** Point
  projection is good (83.4% within 1 m, median 0.339 m), but 174 occupied cells
  have precision **0.678** (<0.80); 32% are sparse outliers. The gate verdict is
  **FAIL**, and no occupancy-map SITL run is attempted.
- The camera-sign bug is still fixed and documented: the opposite sign gives
  55.6% points.

### Why

A good point projection is not a good occupancy map. The grid check catches the
second failure before any planner/flight work. v0.34's "PASS" was only the point
gate; v0.35 makes the full verdict explicit.

## [0.34.0] - 2026-11-13

### Added

- **Offline depth-map quality gate.** `make map-gate` projects a recorded depth
  frame (search frame, explicit pose row 215) into local ENU and checks it
  against the known wall/pillars. It passes: **1080 points, 83.4% within 1 m,
  median 0.339 m**.
- The gate found the camera-sign bug behind the failed occupancy-map attempts:
  the opposite sign gives **55.6%** and a 0.827 m median.

### Why

The occupancy-map attempts failed before planning; the projection convention was
wrong. The gate makes that check explicit, fixed and reproducible without flying.
It is not an occupancy grid: no map planning or SITL map run is claimed in this
release.

## [0.33.0] - 2026-11-13

### Fixed

- **gate-safe: 20/20, 0 contacts.** The gate mission now targets an east
  **stand-off at local 8.2 m** (target_0 error ≤0.751 m) with **0.8 m inflation**
  and **0.05 m waypoint tolerance**; target_0 itself is only 0.8 m from the wall.
  Result: 20/20, clearance min 0.787 m, 0 contacts.
- **double-safe: 20/20, 0 contacts.** The retained double-gate mission uses
  **1.0 m inflation, 0.05 m waypoint tolerance and a 100 s budget**. Result:
  20/20, clearance min 0.781 m, 0 contacts.
- The old gate 17/20 (59 contacts) and gate-double 15/20 (5 contacts) samples are
  preserved; they were the evidence that the 5/5 claims were illusions.

### Why

The failing gate landing was a geometry problem: target_0 is 0.8 m from the wall,
inside the propeller envelope. The safe answer is a stand-off, as in the earlier
global mission. The double gate needed the same 1.0/0.05 margin that made target1
safe. This is a design change, not a hidden threshold tweak.

## [0.32.0] - 2026-11-12

### Changed

- **The gate and gate-double 5/5 claims were small-sample illusions.** At n=20:
  gate is **17/20** (3 failures, 59 contacts; 20/20 landings), gate-double is
  **15/20** (5 failures, 5 contacts; 18/20 landings).
- gate-target1 at 100 s remains the best safety result: **20/20 landings, 0
  contacts, 19/20 final-row** (one post-landing drift).

### Why

A 5-run sample cannot distinguish a robust task from a 15–25% failure rate. The
20-run suite overturned the two "verified" gate claims. No new tuning is claimed;
the failures are preserved in `results/repeat/`. This is the counterexample to
using small samples as acceptance evidence.

## [0.31.0] - 2026-11-12

### Fixed

- **The 19/20 target1 result was a final-row artifact, not a landing miss.** Run
  16's landing row is **0.285 m**, but the recorder's post-landing final CSV row
  drifted to **2.149 m**. The 100 s sample is **20/20 successful landings, 0
  contacts**; the final-row metric remains **19/20** and is kept as a caveat.
- No control change: this release documents the landing-vs-final-row distinction
  and updates README/verification accordingly.

### Why

The previous release called the run a target miss. The landing row proves the
mission reached and landed on target_1; the final row is after the mission. Both
numbers are now shown, and target1 is **✅ 20/20 landings / ⚠️ 19/20 final-row**,
not an unqualified 20/20.

## [0.30.0] - 2026-11-12

### Fixed

- **The target1 failures were a time-budget problem, not another margin
  problem.** Keeping the 1.0/0.05 path and raising only `max_mission_s` from 70
  to **100 s** gives **19/20**: 0 contacts, 20/20 landings, target error
  0.114/0.461/2.149 m, clearance 0.756/1.136 m. The single failure is a 2.149 m
  target miss, not a crash or timeout.
- `scripts/repeat_target1.sh` now reproduces the 100 s `gate-target1-time`
  sample.

### Why

The preserved trace showed GOTO starting 18 s after takeoff and the 70 s budget
expiring 3.85 m short of target_1, with 0 contacts. The catastrophic 186-contact
run was a separate failure, but the 100 s sample has none. This is an improvement,
not a 20/20 claim: target1 remains ⚠️ 19/20 with one target miss.

## [0.29.0] - 2026-11-12

### Changed

- **gate-target1 is downgraded again: n=20 is 16/20, not 10/10.** The 1.0/0.05
  margin looked perfect at n=10, but the next ten runs produced 4 failures:
  runs 15, 16 and 18 timed out without reaching target_1; run 17 had a
  catastrophic gate strike (186 contacts, target error 7.19 m). The target1
  scenario is **not robust**; README/verification are downgraded to ⚠️.
- gate remains 5/5; gate-double remains 5/5.

### Why

The 10/10 margin sample was a small-sample illusion. n=20 shows two failure
modes — timeout and catastrophic contact — that the 5/5 and 10/10 samples did
not see. No new tuning is claimed in this release; the failures are preserved in
`results/repeat/`. `make repeat-target1-20` reproduces the twenty-run sample.

## [0.28.0] - 2026-11-11

### Fixed

- **gate-target1 is now 10/10 with a real margin.** The 0.8 m inflation / 0.1 m
  tolerance configuration reached only 9/10; one run still had a gate contact.
  The retained mission uses **1.0 m inflation / 0.05 m waypoint tolerance** and
  passes **10/10**, target 0.133/0.307/0.524 m, clearance 0.786/0.943 m, 0
  contacts.
- `make repeat-target1-10` (`scripts/repeat_target1.sh`) reproduces the ten-run
  margin sample.

### Why

The 0.8/0.1 5/5 claim was too optimistic; n=10 found a contact at 0.704 m reported
clearance. Increasing the inflation to 1.0 (effective gap 0.4 m) and cutting the
waypoint tolerance to 0.05 gives 10/10. The original 0/3 and 0.8/0.1 9/10 samples
are preserved, not overwritten. n=10 is still small and SITL-only.

## [0.27.2] - 2026-11-11

### Fixed

- **Reverted the v0.27.1 apt-universe workaround.** The docker/ROS job logs show
  `Could not resolve 'archive.ubuntu.com'` / `security.ubuntu.com`, not a missing
  package component. The test job was green. Adding `software-properties-common`
  made the same DNS failure fail earlier. CI's docker image and ROS apt install
  remain blocked by that external DNS outage; the repository change is reverted.

## [0.27.0] - 2026-11-11

### Changed

- **Expanded gate-target1 to ten repeats.** Five additional fixed-configuration
  runs bring that scenario to n=10. The result is **9/10**, not 10/10: run 8 had
  one gate contact with 0.704 m reported clearance. The configuration is improved
  over the original 0/3 but is **not proven robust**.
- gate remains **5/5** and gate-double **5/5** at n=5.

### Why

A 5/5 sample was not enough: the tenth target1 run found a contact. The honest
status is "improved, still flaky", and the README/verification table is downgraded
from ✅ to ⚠️ for that scenario. No tuning was applied in this release; the failure
is documented before any further fix.

## [0.26.0] - 2026-11-11

### Added

- **Expanded repeatability sample.** `make repeat5` runs gate, gate-target1
  (fixed) and gate-double five times each, in addition to the original 3× suite.
  The expanded table is `results/repeat_report.md`.
- Results: gate **5/5** (target mean 0.489 m, clearance min 0.810 m), gate-double
  **5/5** (0.260 m, 0.544 m), gate-target1 fixed **5/5** (0.247 m, 0.684 m).
  The original gate-target1 0.5/0.2 configuration remains **0/3** (4 contacts,
  0.018 m minimum).

### Why

n=3 was enough to catch the flaky gate-target1 configuration but not enough to
see the tail of the gate target error (0.783 m at n=5). The expanded sample keeps
the original failures visible and makes the retained configurations' minima and
variances explicit. n=5 is still small and SITL-only.

## [0.25.0] - 2026-11-11

### Added

- **Repeatability suite.** `scripts/repeat_scenarios.sh` runs gate,
  gate-target1 and gate-double three times each with a fresh simulator and
  preserves per-run summaries/landings under `results/repeat/`.
  `scripts/repeat_report.py` aggregates them into `results/repeat_report.md`.
- Repeat results: gate **3/3**, gate-double **3/3**, gate-target1 original
  **0/3** (4 contacts, 0.018 m minimum clearance), gate-target1 fixed
  **3/3** (0.684 m minimum).

### Fixed

- `config/mission_gate_target1.yaml` now uses **0.8 m inflation and 0.1 m
  waypoint tolerance**, the same fix that made gate-double robust. The v0.23
  single-pass gate-target1 claim was not repeatable.

### Why

One clean SITL pass is not a reliability claim. Repeating the three recent
doorway missions exposed a flaky gate-target1 configuration that a single run
had hidden. The suite is now the acceptance path for these tasks; n=3 is still
small, and the result remains SITL-only.

## [0.24.0] - 2026-11-11

### Added

- **Two doorways before target_1.** `target_tracking_gate_double.sdf` adds a
  second gate at world x = 12.2 with its 2.4 m gap on the south side; gate 1 stays
  at x = 1.2 with its gap on the north. `config/mission_gate_double.yaml` gives
  the planner four segments and `make gate-double` runs the north/south zigzag to
  target_1.
- One run: **5 waypoints around 4 segments**, final target error **0.082 m**,
  landing **0.404 m** target 1 `success=True`, clearance **0.45 m**, **0**
  contacts on all four segments, 934 depth frames, 74.5 s.

### Why

A single doorway is a local detour; two offset doorways force a real multi-leg
route (north through gate 1, south through gate 2, then to the target). The first
attempt with 0.5 m inflation and 0.2 m waypoint tolerance clipped a corner (1
contact); the retained mission uses 0.8 m and 0.1 m.

## [0.23.0] - 2026-11-11

### Added

- **Offset doorway before target_1.** `target_tracking_gate_target1.sdf` places
  the 2.4 m gate at world x = 9.2 with its gap centred at y = 2.4; target_1 is
  at (20, 0). `config/mission_gate_target1.yaml` gives the planner both segments
  and the goal at target_1, and `make gate-target1` runs it.
- `scripts/avoidance_report.py --target-id` lets the report measure target_1
  instead of target_0; `scripts/run_avoidance.sh` passes `TARGET_ID`.
- One run: **3 waypoints through the offset gap, then a turn to target_1**,
  target error **0.277 m**, landing **0.425 m** target 1 `success=True`,
  clearance **0.42 m**, **0** contacts, 822 depth frames, 62.4 s.

### Why

The offset-doorway idea failed for target_0 because target_0 sat behind the
lower segment, 0.7 m from its face. Moving the gate away from a far target
(target_1 at 20, 0) gives the same turn-through-a-gap task with a clean landing.
The report can now measure a non-zero target id.

## [0.22.0] - 2026-11-11

### Added

- **Doorway traversal and target landing.** `target_tracking_gate.sdf` turns the
  solid wall into two segments with a 2.4 m gap at y ∈ [-1.2, 1.2].
  `config/mission_gate.yaml` gives the planner both segments and sets the goal to
  target_0 itself, not the east stand-off. `make gate` runs it.
- One run: **1 waypoint through 2 gate segments**, final target error **0.49 m**,
  landing **0.275 m** `success=True`, clearance **1.17 m**, **0** contacts on
  either segment, 639 depth frames, 42.4 s.

### Why

Every earlier global run stopped at a stand-off because target_0 was 0.7 m from a
solid wall. A doorway is the realistic version: the target is reachable, and the
planner must thread a gap. The straight one-waypoint answer is correct because the
gap is aligned with the target; the result verifies the traversal and landing, not
a turn inside a narrow passage.

## [0.21.0] - 2026-11-11

### Added

- **Two rotated obstacles.** `target_tracking_rotated_multi.sdf` adds a
  45-degree pillar with its own contact sensor to the rotated world;
  `config/mission_global_rotated_multi.yaml` gives the planner both rotated
  boxes and `make global-rotated-multi` runs it.
- One run: **3 waypoints around 2 obstacles**, final target error **0.586 m**,
  landing **0.439 m** `success=True`, exact wall clearance **0.698 m**, **0**
  contacts on the wall or the pillar, 664 depth frames, 43.6 s.

### Why

The rotated-box support was only exercised on one obstacle. Two rotated boxes
test the combined route and the second contact sensor without changing the
planner again. Both boxes remain hand-entered and static; the reactive stop is
disabled.

## [0.20.0] - 2026-11-11

### Added

- **Rotated-box planning.** `Box` gains `angle_rad`; `contains()` rotates the
  query point into the box frame, so grid A*, inflation and line-of-sight work
  for a wall rotated about z. The report gains `point_to_box_distance()` and
  measures the exact rotated shape instead of an axis-aligned bound.
- `sim/worlds/target_tracking_rotated.sdf` (30° wall),
  `config/mission_global_rotated.yaml`, `config/rotated_obstacle.yaml`, and
  `make global-rotated`.
- One run: **2 waypoints around 1 rotated obstacle**, final target error
  **0.218 m**, landing **0.391 m** `success=True`, exact clearance **0.509 m**,
  **0** contacts, 580 depth frames, 42.6 s.

### Why

The global planner could only represent axis-aligned boxes, so a wall at an
angle had to be approximated. Rotating the point into the box frame is a small,
testable change that makes the planner exact for this case while keeping the rest
of the stack unchanged.

## [0.19.0] - 2026-11-11

### Added

- **One-shot perception-to-planning.** `global_perception` starts the map empty;
  when the depth gate stops in cruise, the offboard turns `nearest_m` plus the
  current pose and yaw into one conservative axis-aligned box
  (`global_perception_width_m`, `global_perception_thickness_m`), replans, and
  ignores the reactive stop for the rest of the mission.
- `config/mission_global_perception.yaml` (`make global-perception`).
- One run: initial plan 1 waypoint / 0 obstacles; stop at 20.2 s at 2.46 m; box at
  `(6.57, 0.17)`, 0.40 × 4.00 m; replan 3 waypoints around 1 obstacle; target
  **0.777 m**, landing 1.13 m `success=True`, minimum clearance **0.732 m**,
  **0** contacts, 698 depth frames, 46.4 s.

### Why

The known-map demos had the boxes by hand. This is the smallest honest
perception-to-planning step: one measured range, one box, one replan. It proves
the handoff without claiming an occupancy map or replanning after the handoff;
the next step is accumulating depth points instead of one range.

## [0.18.0] - 2026-11-11

### Added

- **Multi-obstacle known-map planning.** `config/mission_global_multi.yaml`
  (`make global-multi`) gives the A* the wall and both search pillars as three
  boxes; 0.9 m inflation closes the gap between the pillars, so the route goes
  around the outside.
- One run: **3 waypoints around 3 obstacles**, final target error **0.616 m**,
  landing 1.001 m `success=True`, minimum wall clearance **0.959 m**, **0**
  contacts, 686 depth frames, 46.2 s (463 rows).

### Why

The single-wall demo could be solved with one detour. Three boxes force the
planner to route around a union, which is the next thing the local stack cannot
do. The map is still hand-entered and the reactive stop is still disabled; this
is a planner test, not perception.

## [0.17.0] - 2026-11-11

### Added

- **Known-map global planning.** `src/uav_tracking/planning/global_planner.py`
  adds a 2-D grid A* around inflated axis-aligned boxes with line-of-sight
  simplification. The offboard plans once per goal from `global_obstacles`,
  follows the waypoints, and takes the final target.
- `config/mission_global.yaml` (`make global`) uses the wall map at local
  `(6.7, 0)`, 0.5 m inflation, a pre-goal at `(8.2, 0)` and
  `avoidance_stop_enabled: false`.
- One run: **3 planned waypoints**, final target error **0.24 m**, landing
  0.216 m `success=True`, minimum clearance **0.554 m**, **0** contacts, 640
  depth frames, 42.5 s.

### Why

The local stack had no path before the obstacle. A known map is the smallest
honest way to add one: it proves the plan-and-follow interface without claiming
perception. The stand-off and the disabled reactive stop are deliberate; target_0
is too close to the wall for a clean landing, and this run tests the planner, not
the local avoidance.

## [0.16.2] - 2026-11-11

### Fixed

- The two search pillars are now at `(-1.5, -0.8)` and `(-1.5, +1.8)`, placing
  both inside the side strips at the stop. Every stopped row is `blocked`
  (left 2.75 → 2.70 m, right 1.91 → 1.88 m); the earlier attempts had one strip
  open at the stop.
- One run: stop at 17.9 s, `side-search left` → `search found a side`, 1.93 m
  search step, 3.36 m lateral leg, final target error **0.669 m**, landing
  0.663 m `success=True`, minimum clearance **0.869 m**, **0** contacts, 1177
  depth frames, 78.4 s.
- The v0.16.1 caveat is resolved: the both-strips-blocked state is present on
  the stopped rows, not only during the search.

## [0.16.1] - 2026-11-11

### Fixed

- The right search pillar moved from `(-1.5, -1.5)` to `(-1.5, -1.0)`, putting it
  inside the left side strip at the stop. The blocked frame now reads
  **L 2.61 m / R 1.98 m**, both inside the 4.0 m floor (the earlier frame read
  L 9.47 / R 2.05).
- The recorder saves a frame whenever the depth label becomes `blocked` and
  draws the two side strips on it, so the search trigger is visible.

### Evidence

One run: stop at 17.6 s, `side-search left` → `search found a side`, 1.95 m
search step, 3.31 m lateral leg, final target error **0.381 m**, landing 0.506 m
`success=True`, minimum clearance **0.836 m**, **0** contacts, 1181 depth frames,
78.6 s.

### Caveat

The both-blocked frame is captured **during** the search; the first stopped rows
still read left 7.66 / right 2.47, so the search starts from the latched
`blocked` label rather than a stable both-blocked stop. A stop that is blocked on
both sides for several frames remains unverified.

## [0.16.0] - 2026-11-11

### Added

- **A blocked stop can side-step and re-read.** A `SEARCH` phase shifts
  `search_step_m` (2 m) toward the freer side, re-reads, and starts the L from
  the searched position if a side is free; bounded by `search_max_attempts`.
- `target_tracking_search.sdf` adds two 6 m side pillars with contact sensors;
  `config/mission_search.yaml` (`make search`) uses a 4.0 m floor and no back-off.
- One run: stop at 17.9 s, `side-search right` → `search found a side`, 2.1 m
  search step, 3.0 m lateral leg, final target error **0.537 m**, landing
  0.652 m `success=True`, minimum clearance **1.221 m**, **0** contacts, 1072
  depth frames, 74.4 s.
- The recorder can save an indexed frame per stop with the side-strip overlay;
  the retained `search_depth_frame.png` documents the caveat.

### Why

The back-off moves along the approach only. A lateral shift is the other local
degree of freedom, and it is enough when the obstacle ends just beyond the side
strip. The retained run proves the SEARCH transition and recovery; it does **not**
prove a stop where both strips are simultaneously below the floor. At the stop
frame the left strip reads 9.47 m and the right 2.05 m; the `blocked` label that
started the search arrived 0.7 s after the stop. That caveat is in the README and
`docs/search.md` rather than hidden.

## [0.15.0] - 2026-11-11

### Added

- **The back-off distance is measured, not configured.** The depth node publishes
  `/avoidance/side_clearance` (`std_msgs/Float32MultiArray`, `[left_m, right_m]`,
  NaN for no return). The controller computes
  `clamp(backoff_target_m - max(left, right), min_step, max_step)` and passes it
  to `DetourPlanner.set_backoff_step()`; the trace records the chosen step.
- `config/mission_adaptive.yaml` (`make adaptive`) uses the phase-4 barrier world,
  a 6.0 m floor and a 6.0 m target, with `detour_backoff_m: 0.0`: without the
  measured step it would hold.
- The recorder logs `left_m`, `right_m` per row.
- One run: stop at 18.9 s, left 3.20 m / right 2.32 m, computed step **2.00 m**,
  2.02 m of travel, left after it, 3.566 m lateral leg, 7.5 m forward, final
  target error **0.618 m**, landing 0.572 m `success=True`, minimum clearance
  **0.47 m**, **0** contacts, 1001 depth frames, 66.6 s.

### Why

A fixed step is still a guess about how far the obstacle reaches. The depth node
already measures both sides; using the better one to size the retreat is the
smallest closed-loop improvement. It is open-loop between steps (the 1:1 growth
assumption), and this flight needed only one step; the loop remains the fallback.

## [0.14.0] - 2026-11-11

### Added

- **The back-off can repeat until a side clears.** `backoff_max_attempts` keeps
  stepping `backoff_m` straight back, re-reading the strips at each new position;
  the trace says `still blocked: backing off again (n/max)`. If the budget runs
  out, the planner holds. `HOLDING` after a back-off no longer resumes just
  because the gate reads clear: backing away makes the gate clear while the
  obstacle is still in front.
- `config/mission_backoff_sweep.yaml` (`make backoff-sweep`) uses the phase-4
  barrier world, a 6.0 m side floor and 0.2 m steps with a 0.05 m reach tolerance.
- One run: stop at 17.9 s, four back-off attempts (`2/4`…`4/4`), 0.62 m of
  back-off travel, **left** at the last step, 3.772 m lateral leg, 6 m forward,
  final target error **0.852 m**, landing 0.808 m `success=True`, minimum
  clearance **0.639 m**, **0** contacts, 1212 depth frames, 80.6 s.

### Why

A single fixed back-off distance is still a guess. Repeating the same small step
and making a fresh decision at each position is the smallest loop that can find a
clear side at an unknown distance — and the budget stops it from reversing
forever. It is still a straight-back sweep, not a search in two dimensions.

## [0.13.0] - 2026-11-11

### Added

- **Both sides blocked can now recover by backing off.** `DetourConfig.backoff_m`
  adds a `BACKOFF` phase: the planner drives straight away from the approach by
  2 m, re-reads the left/right strips and starts the L from there if a side is
  free. If neither clears it enters `HOLDING` and does not repeat.
- `config/mission_backoff.yaml` (`make backoff`) uses the phase-4 barrier world
  with a 4.0 m side floor (`config/depth_backoff.yaml`). The forward leg is 7 m:
  5 m from the back-off point clipped the barrier's north edge on the return.
- One run: stop at 19.7 s, back-off 1.63 m measured (2.0 m waypoint, 0.5 m
  tolerance), **left** side at the back-off point, 3.254 m lateral leg, 7 m
  forward, final target error **0.831 m**, landing 0.684 m `success=True`,
  minimum clearance **0.595 m**, **0** contacts, 882 depth frames, 58.6 s.

### Why

Phase 4 held, which is safe but leaves the mission stuck. If the obstacle is
narrow enough that its edges leave the side strips once the vehicle is a little
further back, a single controlled back-off is enough to find a side. It is still
one fixed distance and one retry, not a search; if it fails it holds.

## [0.12.0] - 2026-11-11

### Added

- **Both sides blocked is now a refusal, not a guess.** `choose_side()` takes a
  `min_clearance_m` floor; when both strips are closer than it the depth node
  publishes `blocked`. The controller holds instead of starting a detour and
  latches `blocked` for the rest of the stop, so a one-frame `left`/`right`
  between two `blocked` frames cannot start an escape.
- `detour_start_delay_s` (used by the blocked mission, 1.0 s) holds through the
  settle transient before committing to a side.
- `sim/worlds/target_tracking_blocked.sdf` adds a 4 m barrier across the path
  with its own contact sensor; `config/depth_blocked.yaml` raises the side floor
  to 3.0 m; `make blocked` flies it with the hold report.
- One run: stop at 19.6 s, `blocked` latched 0.6 s later, **held 35.0 s**, settled
  drift **0.129 m**, minimum wall clearance **2.68 m**, **0** contacts on the
  wall and the barrier, 821 depth frames. The mission times out and lands
  4.032 m from target_0 (`success=False`) — the refusal is the expected result.

### Why

Phase 3 chose the freer side, but if both sides are unsafe it still guessed the
less-bad one. A hold is the honest answer until there is a search behaviour. The
1 s delay and the latch exist because SITL showed the side label changing from
`left` to `blocked` 0.6 s after the stop as the vehicle pitched; committing on
the first frame chose the wrong answer.

## [0.11.0] - 2026-11-11

### Added

- **The detour side is measured, not fixed.** `side_clearance()` compares the
  nearest return in a left 20% and a right 20% strip outside the centre ROI;
  `choose_side()` applies a 0.5 m margin and the depth node publishes
  `/avoidance/clear_side`. The planner uses the value at the first stopped tick
  when `detour_auto_side: true`; `detour_side` stays the fallback. The whole-run
  majority is not the decision — after the detour the free side often flips.
- `sim/worlds/target_tracking_detour.sdf` adds a 6 m side pillar in the right
  strip (clear of the wall, so static bodies do not overlap), with its own
  contact sensor. `make auto-detour` flies it; the report checks the side label
  and that the lateral direction matches it, in addition to the phase-2 checks.
- One run: stop at 18.5 s, side at the stop **left**, 4.181 m lateral leg, gate
  released at 22.7 s, final target error **0.714 m**, landing 0.591 m
  `success=True`, minimum clearance **0.688 m**, **0** contacts on the wall and
  the pillar, 790 depth frames.

### Why

A fixed side is a guess. The smallest honest improvement is to look at the two
places a forward depth camera can see beside the nose and pick the freer one. It
still does not search when both are blocked, and it still has no map; the docs
say so.

## [0.10.0] - 2026-11-11

### Added

- **An L-shaped detour around the wall.** Phase 2 of avoidance: when the depth
  gate stops the approach, the vehicle flies 3.5 m to a fixed side, 5 m forward
  past the wall's face, and resumes the waypoint once the gate has been clear for
  a second. The forward leg is not decoration: the target is 0.8 m behind the
  wall, and a diagonal back from the lateral point cuts the corner. The pure
  planner is `src/uav_tracking/control/detour.py`, with 20 unit tests; it extends
  the forward leg once and holds if the gate never clears.
- `config/mission_detour.yaml`, `make detour`, and `avoidance_report.py --mode
  detour`: the same orchestration produces either the phase-1 hold or the phase-2
  detour, with separate `detour_*` evidence files. The report checks eight
  things: stop, detour started, lateral distance, gate release, target reached,
  clearance, zero contacts and depth frames.
- The accepted run reaches target_0 with a **0.527 m** final error and lands
  `success=True` at 0.63 m, with **0.999 m** minimum wall clearance and **0**
  contacts in 791 depth frames. The first attempt used a 3 m forward leg, grazed
  the wall's corner and registered contacts; the forward leg is 5 m.

### Why

Stopping is safe but not useful: the mission has not reached its target. The
smallest step that is still honest is a fixed-side L around one known obstacle,
not a planner. The report refuses a run that touches the wall, misses the target
or never releases the gate, so the number in the README cannot be a lucky one.

## [0.9.0] - 2026-11-10

### Added

- **A forward depth camera and a reactive stop.** `sim/models/x500_mono_cam_down`
  now carries a 640×480 `R_FLOAT32` depth camera, mounted 0.20 m forward and
  pitched 30° down, next to the nadir tracking camera. `scripts/gz_depth_bridge.py`
  republishes `/depth_camera` as ROS `32FC1`; `src/uav_tracking/perception/depth_node.py`
  turns it into `/avoidance/stop`. The thresholds, ROI and fail-safe are in
  `config/depth.yaml`; the statistics, hysteresis and watchdog are pure Python in
  `src/uav_tracking/perception/depth.py`, with unit and ROS tests.
- **The controller holds instead of advancing.** `offboard_node` latches the
  vehicle position on the first stopped tick and holds the horizontal setpoint,
  but only in `GOTO` — takeoff, hover and landing keep their commands. A 1.0 s
  watchdog treats a `/avoidance/stop` stream that stops arriving as a stop; before
  the first message it is inactive, so missions without the depth node are
  unchanged. `MissionConfig.heading_yaw_deg` makes the camera face the approach
  (90° east here); the previous fixed 0° was only harmless because the tracking
  camera is nadir.
- **A scenario and a harness.** `sim/worlds/target_tracking_obstacle.sdf` adds a
  6 m wall 0.8 m in front of `target_0`, with a contact sensor;
  `config/mission_avoidance.yaml` is a one-waypoint patrol at 0.6 m/s. `make avoid`
  runs the headless flight and `scripts/record_avoidance.py` writes the pose, depth
  distance, stop flag and contacts. `scripts/avoidance_report.py` checks the run
  and writes `results/avoidance_summary.json`; it fails on no stop, insufficient
  clearance, drift or a contact. One run: stop at 19.8 s, held 25.1 s, settled
  drift 0.124 m, min clearance 2.204 m, 0 contacts, 822 depth frames.
- `docs/avoidance.md`, four troubleshooting entries, and a positive test of the
  wall contact sensor (a dropped box produced 4632 messages).

### Why

Stopping is the safety floor before path planning, and it is the last item on the
market checklist that can be verified in simulation without new hardware. The
design is deliberately the smallest one that can be measured: one camera, one
boolean, one hold. Going around the wall is phase 2; claiming it here would make
the verified table lie.

## [0.8.0] - 2026-11-10

## [0.7.0] - 2026-11-10

### Added

- **One pipeline over a capture.** `scripts/pipeline.py` (and `make pipeline`)
  runs the QA report, the shot sheet and the GeoJSON export in one pass and
  returns a single verdict: on the north-cube flight the shot standard passes,
  the data quality fails, and the summary says both. Output in
  `results/pipeline.json` and `results/pipeline.geojson`.
- **A shot sheet and a checker.** `config/shot_sheet.yaml` states what a usable
  capture of this structure type requires — mounting, ground sample distance,
  framing margin, minimum frames — and `scripts/shot_sheet_check.py` enforces it
  on a recording, naming the reason every rejected frame was rejected. On the
  north-cube flight: `nadir 26/3` frames, with 50 frames rejected for clipping.
  `control/shot_sheet.py` carries the arithmetic and ten tests.
- `control/qa.py:association_confidence()` and the report's confidence columns:
  a per-detection score that multiplies a Gaussian on the distance to the asset
  by how much support the track has. On the north-cube run with the true asset
  position the median is 0.71, and 34 of 76 detections sit below 0.5 — mostly the
  second, spurious track. It is a heuristic, and `docs/enterprise-needs.md` says
  so instead of implying a calibrated probability.

## [0.6.1] - 2026-11-10

### Added

- `scripts/qa_report.py` takes the asset position as an input (`--asset`) and
  reports detection coverage per flight phase; a moved target no longer reads as
  a broken projection, and takeoff frames no longer drag the average down. The
  metrics run end to end on a generated capture in `tests/test_qa_capture.py`,
  so a change in the detector or the projection fails a test.
- `make qa CAPTURE=<dir>` wraps the report.

## [0.6.0] - 2026-11-10

### Added

- `scripts/export_geojson.py`: a recorded flight becomes a GeoJSON feature
  layer — every detection projected with the recorded pose, with track id,
  timestamp, confidence and the local ENU offsets kept in the properties. Five
  tests pin the ENU-to-WGS84 conversion.
- `docs/enterprise-needs.md`: a drone service provider's five data-quality
  failures and four utilities describing their next requirement, read against
  this repository.
- `docs/model-card.md`: the governance document — intended use, data provenance,
  metrics, failure modes, and what it does not certify.
- `scripts/qa_report.py` and `control/qa.py`: a data-quality report over a
  recorded flight — detection coverage, longest gap, track continuity, and the
  distance from every detection to the asset it is associated with. Six tests on
  the arithmetic; the script exits non-zero when a run fails its thresholds.
  Sample reports are in `results/qa_static.json` and `results/qa_moving.json`.

## [0.5.0] - 2026-11-10

### Added

- **Motion model in the tracker.** `Track` carries a smoothed velocity and a
  capped constant-velocity prediction; association scores the last box and the
  predicted one, then falls back to nearest predicted centre within a gate, which
  is what lets a target bootstrap its velocity. Seven tests cover a fast target
  keeping its id, a missed frame, two crossing targets and the cap.
- **Moving-target recording.** `scripts/move_target.py` drives a target with
  `gz service set_pose`; a flight with the cube moving 3 m at 0.5 m/s recorded
  120 airborne frames and the tracker held one id across 88 detections
  (`results/v07_moving_target.txt`). At that speed plain IoU suffices; the
  motion model earns its place when the per-frame shift exceeds the overlap
  window, which the unit tests set up.
- **Multi-target patrol.** `patrol_waypoints` in `config/mission.yaml` turns the
  mission into an ordered route: fly each local ENU waypoint, hover, land after
  the last. One SITL run with two waypoints 20 m apart visited both and landed
  0.44 m from the second target (`results/v06_patrol.csv`).
- `control/patrol.py`: the queue as a pure module with six tests;
  `MissionConfig.patrol_waypoints` and `Observation.goal_pending` wire it in.
- `scripts/run_e2e.sh` accepts `MISSION_CONFIG`, so a patrol route can be a
  generated file instead of an edit to the shipped config.

### Fixed

- A patrol leg used to be overridden by the detection of the target it had just
  left, and the last waypoint sent the vehicle back toward the first target. The
  legs are now waypoint-driven and the mission ends with an explicit
  `request_land`.
- A waypoint goal has no image stamp; the latency measurement dereferences the
  detection message only when there is one.

## [0.4.0] - 2026-11-10

### Added

- **A YOLO backend that flies.** `scripts/label_real_frames.py` produces
  real-domain labels from geometry: the colour baseline finds the cube, its pixel
  is projected to the ground with the recorded pose, and the cube's known 0.3 m
  corners are projected back into the image with `ground_point_to_pixel` (the
  inverse of the projection, round-trip tested). Fine-tuning the synthetic
  checkpoint on 59 such frames took the predicted boxes from 436–490 px for a
  54 px cube to 32–45 px, with centres within 3 px of the baseline's.
- Six closed-loop trials with that model: 1.265, 0.822, 0.386, 1.066, 1.321 and
  1.235 m — **6/6 within the 1.5 m tolerance**, median 1.15 m
  (`results/v05_yolo_real.csv`). The README table has the YOLO row it had been
  carrying an empty slot for, with the narrow domain written next to it.

### Changed

- README results split into the baseline column and the YOLO column, both with
  their trial counts.

## [0.3.0] - 2026-11-10

### Added

- **Attitude-aware projection.** `projection.py` takes the vehicle's PX4 roll and
  pitch, builds the body-to-ENU rotation and intersects the pixel ray with the
  ground instead of assuming a level camera. Ten degrees of pitch at 5 m is
  0.88 m of ground error, which is what the failing YOLO trials were losing to.
  With both angles at zero the result is unchanged and every existing projection
  test passes untouched; eight new tests pin the attitude cases.
- `scripts/capture_pose_frames.py` records frames, odometry and attitude
  together, and `scripts/compare_backends.py` runs two detectors on the same
  recorded frames and projects both with the same pose. `run_trials.sh` starts
  the recorder when `CAPTURE_DIR` is set, one directory per trial.
- `scripts/make_synthetic_dataset.py` and `scripts/harvest_negatives.py`: a
  seeded nadir dataset and background frames harvested from the demo GIF.
- `docs/model.md`: what was trained, the decoder bug it exposed, the controlled
  comparison, and the replay that named the pitch problem.

### Changed

- Three trials per backend after the fix (`results/v04_attitude.csv`): baseline
  0.86/1.00/0.66 m, YOLO 0.64/1.57/1.49 m. The 2.2 m YOLO failure mode is gone.
  The detector's remaining 0.6 m bias kept it at the edge of tolerance at that
  point; 0.4.0 removes it.

### CI

- The image build retries `apt-get update`; a mirror mid-sync failed a release
  job after twenty minutes of fetching.

## [0.2.1] - 2026-11-10

### Fixed

- `perception/yolo.py` decoded a channel-first export `(1, 4 + C, N)` as if the
  five channels were five boxes: every detection carried coordinates from the
  wrong axis and a "confidence" above 1. The YOLO backend could never have flown
  before this fix. Two tests cover channel-first tensors, including a single-box
  export.
- `scripts/detect_images.py` no longer imports the ROS node module (it needed
  `rclpy` to evaluate images), accepts `--imgsz`, and allows `--out` outside the
  repository.
- `scripts/run_e2e.sh` preflight had a broken `else` that made every run report
  "MISS rclpy" and exit before starting the nodes.

## [0.2.0] - 2026-11-10

### Added

- `control/geofence.py`: every horizontal setpoint is clamped to
  `geofence_radius_m` (30 m by default) around the spawn point, so a bad estimate
  becomes a boundary command instead of a flight away.
- `max_mission_s`: a mission that never converges lands instead of hovering until
  the battery decides (disabled by default).
- `confirm_frames`: arrival, reacquisition and the end of a loss hover need
  several consecutive frames with a target (3 in the shipped config). A single
  bad projection during a search produced a 5.6 m miss without it.
- `scripts/run_trials.sh` / `make trials N=3`: the trial procedure as a script,
  restarting the simulation between runs.

### Changed

- Verified with three runs on the same targets: 0.94 m, 1.01 m and 1.49 m, all
  inside the 1.5 m tolerance (`results/v02_validation.csv`). The nine-row table
  in the README remains the v0.1.0 measurement; this release changes safety
  behaviour only.

## [0.1.0] - 2026-11-09

### Added

- The closed loop: a detector node (colour baseline, optional ONNX backend), an
  offboard node that projects detections to the ground, filters, tracks and flies
  to them, and the shared `uav_interfaces` messages between them.
- The pieces that made it measurable: mission recorder, state trace, landing
  error and latency CSVs, and the scripts that turn them into the README table.
- The reproducibility layer: `patches/px4-v1.15-gz-magnetometer.patch` with
  `make patch-px4`, `requirements.lock.txt`, `SECURITY.md`, Dependabot, a
  `docker` CI job that builds and tests the image, and checkers for links, README
  claims and dependency drift.
- `main` protection: `test` and `docker` must pass, history is linear, force
  pushes and deletions are disabled.

### Measured

- Nine SITL trials, three per target, all successful: **0.73 m median landing
  error**, p95 1.14 m; end-to-end latency p50 143 ms / p95 272 ms over 18,222
  samples (`results/landing_error.csv`, `results/latency_raw.csv`).
