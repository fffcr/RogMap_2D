# AGENTS.md

# Project Agent Code of Conduct

This file is the unified code of conduct for AI agents, Codex, Claude, superpower skills, and multi-agent workflows in this repository.
All code modification, auditing, refactoring, parameter tuning, and documentation tasks must read and follow this file first.

This repository is the ROG-Map local map package in the RoboMaster navigation pipeline, containing modules such as the probabilistic occupancy map, sliding-window local map, inflation map, ESDF, 2D projection, ray casting, ROS 2 wrapper, launch, and parameter files. The repository contains mapping and publishing logic that has already been validated on real vehicles, and any modification must take "keep reproducible, minimal change, auditable" as its first principle.

---

## 0. Highest-Priority Restriction: Compilation/Build Restriction

**Do not execute any compile or build operation without the user's explicit permission**, including but not limited to:

- `colcon build`
- `catkin build` / `catkin_make`
- `cmake` build
- `make` / `ninja`
- `cargo build` / `cargo check`
- `npm run build` / `yarn build`
- Any other command that triggers code compilation or linking

Before executing any compile/build command, you must first confirm with the user and obtain explicit permission.

Low-risk checks that may be run before confirmation include:

- `grep` / `rg`
- `find`
- `ls`
- `sed` / `cat`
- `python3` static parsing scripts
- XML syntax parsing (`package.xml`)
- YAML syntax parsing
- Python launch file syntax checking (`ast.parse`, without generating bytecode)
- git diff / git status
- Static checks that do not trigger compilation, linking, or code generation

If you are unsure whether a command will trigger a build, you must ask the user first.

## 0.1 Highest-Priority Restriction: No Version-Control Commit Operations

**Do not execute any commit-type operation that would change Git history, the Git index, a remote repository, a branch, or a tag state**, regardless of whether the user asks to modify code; the Agent must never commit on its own initiative.

Forbidden commands include but are not limited to:

- `git add`
- `git commit`
- `git commit --amend`
- `git push`
- `git tag`
- `git merge`
- `git rebase`
- `git cherry-pick`
- `git revert`
- `git reset --hard`
- `git checkout -- <file>` / `git restore <file>` and other commands that overwrite working-tree changes
- `gh pr merge`, `gh release create`, and any other command that produces commits, merges, releases, or remote changes

Allowed read-only Git checks include:

- `git status`
- `git diff`
- `git log`
- `git show`

The Agent is only responsible for modifying working-tree files and explaining changes, not for staging, committing, pushing, tagging, or merging.
Even after a task is complete, the Agent may only remind the user to review and commit themselves; it must not perform any commit operation on the user's behalf.

## 0.2 Highest-Priority Restriction: No writingplans / Plan-Description Tools

**Do not use `writingplans`, Superpower writing plan, plan-description skills, or similar tools to generate plans, refactor plans, test plans, or phase descriptions.**

Execution requirements:

1. Once the user and Agent have discussed and clarified the requirements and boundaries, modify the code or files directly.
2. Do not output lengthy "plan descriptions", "refactor plan descriptions", or "test plan descriptions" before making the actual changes.
3. Do not create `writingplans`-related files.
4. Do not treat plan descriptions as a blocking step before modification.
5. Necessary task boundaries, risks, and check items may be written into the final refactor record or the final reply, but the writingplans workflow must not be invoked.
6. Multi-Agent workflows are only used when the user explicitly requests them, and writingplans must not replace the actual checks of Explorer / Modifier / Auditor.

Brief execution summaries and final check results may be retained, but they must not be expanded in writingplans form.
The core principle is: **After discussion, modify the code directly under the constraints; after completing the modification, provide the summary, check results, and remaining risks.**

---

## 1. Project Background

This repository includes, but is not limited to, the following modules:

- Map core: `SlidingMap` (sliding-window local map and indexing system), `ProbMap` (log-odds probabilistic occupancy), `CounterMap`, `InfMap` (inflation layer), `FreeCntMap` (frontier counting layer).
- Distance field: `ESDFMap` (3D EDT distance field), `Projection2D` / `Field2D` (min-over-z 2D projection field).
- Ray casting and perception input: `RayCaster`, point cloud / odom callbacks, virtual ground and ceiling clipping, obstacle decay.
- ROS 2 wrapper: `ROGMapROS` (`include/rog_map_ros/rog_map_ros2.hpp`), entry point `Apps/rog_map_node.cpp`.
- Build and communication: `CMakeLists.txt`, `package.xml`, `launch/rog_map.launch.py`, `config/rog_map.yaml`.
- Third-party and tools: `include/fmt`, `include/super_utils`.
- Documentation and experiment materials: `docs/`, `docs/ai_refactor_records/`.

The current `CMakeLists.txt` defines `USE_ROS2` and `ORIGIN_AT_CORNER`; the ROS 1 build files under `ros/` and `include/rog_map_ros/rog_map_ros1.hpp` are not part of the current build.
This is the local map package in the competition navigation pipeline, not a mere experimental repository.
Do not casually change the already-validated mapping, projection, and publishing logic for the sake of being "theoretically better".

---

## 2. General Principles

All agents must comply:

1. Do not break already-validated main logic.
2. Do not perform unrelated refactoring.
3. Do not delete historical logic, commented-out branches, or old approaches along the way, unless the user explicitly requests it.
4. Do not introduce a large number of new variables, functions, or modules.
5. Do not change existing topics, frames, parameter names, or message semantics, unless the user explicitly requests it.
6. Do not change module boundaries, unless that is the goal of this task.
7. Do not add high-frequency debug logs.
8. Do not add useless statistics.
9. Do not modify the launch composition, QoS, timers, or callback groups on your own initiative.
10. Do not modify the default values of already-validated mapping parameters on your own initiative.
11. Do not state unverified inferences as established fact.
12. Every non-trivial modification must leave a refactor record.

If the user has not explicitly requested refactoring, prefer:

```text
Minimal change > Local patch > Structural cleanup > Large-scale refactor
```

---

## 3. Use Multi-Agent Workflow When Confirmed by the User

For every non-trivial code modification, if the user explicitly states to use the three-stage workflow:

```text
Explorer Agent → Modifier Agent → Auditor Agent
```

The goal of multiple agents is not to let multiple agents modify things chaotically at the same time, but to reduce the risk of misjudgment through role isolation.
Multi-agent records must not be generated with writingplans, nor may plan descriptions replace real repository checks.

### 3.1 Explorer Agent: Exploration and Fact Confirmation

The Explorer Agent only reads the repository and does not modify code.

Responsibilities:

1. Find the source code, header files, launch, yaml, CMake, and parameter files relevant to the user's requirements.
2. Map out the call chains, data flow, topics, and parameter sources.
3. Distinguish "currently active logic" from "commented/abandoned/historical logic".
4. Flag validated mapping/publishing logic, implicit dependencies, and potential conflicts.
5. Give the Modifier Agent clear modification boundaries.
6. Write the exploration results into the refactor record.

Must check:

- The nodes actually started in launch, their parameters, and the config path.
- Whether the corresponding functions in cpp/hpp are registered, called, or excluded by the `USE_ROS1` / `USE_ROS2` macros.
- The readers and writers of key state (`robot_state_`, `occupancy_buffer_`, `distance_buffer`, `field_`, `map_frame_count_`).
- The publishers, subscribers, QoS, and rate limits of ROS topics.
- Whether parameters come from yaml, `Config` loader defaults, launch overrides, or hardcoding.
- Whether there are static, global variables or class member state that affect multi-instance or cross-thread behavior.
- Whether there are duplicate branches, historical comments, or misleading disabled config items.
- Whether there are modules the user explicitly says must not be touched.

The Explorer Agent is forbidden from modifying files.

### 3.2 Modifier Agent: Minimal Modification

The Modifier Agent may only modify code based on the Explorer Agent's record and the user's goals.

Responsibilities:

1. Make minimal-scope modifications.
2. Preserve existing behavior priorities.
3. Do not perform cleanup, renaming, or refactoring the user did not request.
4. After modification, update necessary comments, parameter descriptions, launch parameters, or record files.
5. If the Explorer's conclusions are found to be incomplete, first supplement the record rather than directly expanding the modification scope.

Forbidden:

- Modifying other modules along the way.
- Adding debug statistics along the way.
- Changing parameter default values along the way.
- Deleting commented-out branches along the way.
- Refactoring class structure along the way.
- Changing topic names, frame_id, QoS, message semantics, or parameter names along the way.
- Changing logic into a "theoretically better" version along the way.

### 3.3 Auditor Agent: Audit and Acceptance

The Auditor Agent does not trust the Modifier's self-report and must re-check.

Responsibilities:

1. Review the diff.
2. Re-grep key variables, nodes, topics, and parameters.
3. Check for out-of-scope modifications.
4. Check whether existing priorities and data flow have been broken.
5. Run static checks within the scope permitted by the user.
6. If a compile/build is needed, first confirm with the user.
7. Give `PASS` or `NEEDS_FIX`.

After the Auditor finds problems, do not perform large-scale self-directed rework.
Record the problems and let the Modifier perform targeted fixes.

---

## 4. Refactor Record Requirements

For every non-trivial task, by default a record file must be created or updated after the modification is complete:

```text
docs/ai_refactor_records/<YYYYMMDD>_<task_name>.md
```

If the user specifies a record file, use the user-specified path.
The refactor record is **post-hoc audit material**, not writingplans, and not a pre-modification plan description.
Do not interrupt the already-confirmed code modification workflow to write a plan, refactor plan, or test plan; after the user and Agent have finished discussing, make the modification directly and then supplement the necessary records afterward.
If the user explicitly requests that no refactor record be written for this task, follow the user's request.

The record file must contain:

```md
# <Task Name> Refactor Record

## User Intent

The user's original goals and key constraints.

## Scope

The scope allowed for modification in this task.

## Out of Scope

Items explicitly not handled in this task.

## Explorer Findings

### Files inspected

### Active logic path

### Data flow

### Risk notes

### Recommended modification boundary

## Modifier Changes

### Files changed

### Key changes

### Behavior preserved

### Behavior intentionally adjusted

### Notes

## Auditor Review

### Checks performed

- [ ] Key path check
- [ ] Diff check
- [ ] Grep check
- [ ] launch / yaml / CMake check
- [ ] Tests or static checks within the scope permitted by the user
- [ ] If a build is needed, explicit user permission has been obtained

### Issues found

### Final result

PASS / NEEDS_FIX
```

When giving the final reply to the user, you must provide:

1. Modification summary.
2. List of modified files.
3. Check results.
4. Refactor record path.
5. `PASS` or `NEEDS_FIX`.
6. If no build was executed, you must state "No build was executed, because AGENTS.md prohibits unauthorized builds".

---

## 5. Establish Task Boundaries Before Modification

Before modification, task boundaries must be clarified internally; the record file may be supplemented after the modification. Do not use writingplans to output a standalone plan description:

### 5.1 Which module does this modification belong to

Options:

- map core / SlidingMap
- probability / ProbMap
- inflation / InfMap / CounterMap
- ESDF / 3D distance field
- projection / Field2D
- raycasting / pointcloud input
- ROS communication / publishing pipeline
- parameter / yaml / config
- build / launch
- documentation / experiment records

### 5.2 What is the goal of this modification

Options:

- bug fix
- strategy adjustment
- performance optimization
- communication pipeline rework
- parameter exposure
- logging/statistics
- historical leftover cleanup
- documentation

### 5.3 Is runtime behavior change allowed

Must be explicit:

- Not allowed: only fix bugs or clean up boundaries.
- Slightly allowed: keep main logic, only fix boundary conditions.
- Allowed: the user explicitly requests a strategy change.

### 5.4 Does it involve validated logic

If so, be especially conservative and state in the record:

```text
This modification involves validated mapping/publishing logic and adopts a minimal-change strategy.
```

---

## 6. Core Map Data Structure Modification Rules

When involving `SlidingMap`, `ProbMap`, `CounterMap`, `InfMap`, `FreeCntMap`, you must comply:

1. The indexing and sliding semantics of `SlidingMap` are the foundation; prefer read-only calls, do not rewrite.
2. Under `ORIGIN_AT_CORNER`, a global index corresponds to the cell center `pos = (id + 0.5) * resolution`; origin is the cell corner, do not mix them up.
3. `mapSliding()` resets cells that slide out of the local map; when modifying it, you must synchronize `resetCell` / `resetOneCell` and the counter state.
4. The sliding of `ProbMap` / `InfMap` / `ESDFMap` / `FreeCntMap` must stay consistent; do not slide only one of them.
5. When modifying the log-odds semantics of `occupancy_buffer_`, you must simultaneously check `classifyProb`, `isKnownFree` / `isOccupied` / `isUnknown`, and `l_free` / `l_occ`.
6. Cell types must keep the semantics of `UNKNOWN` / `KNOWN_FREE` / `OCCUPIED` / `OUT_OF_MAP` / `FRONTIER` stable.
7. Do not casually change `resolution`, `inflation_resolution`, `map_size`, `fix_map_origin`, `virtual_ground_height`, `virtual_ceil_height`.
8. `esdf_resolution` and `resolution` are not the same thing: ESDF is a `CounterMap`, whose resolution is reduced by `inflation_ratio`.
9. When modifying `init()` / `initProbMap()`, you must check that the sliding initialization of all sub-maps is complete.
10. Do not add high-frequency logs or full-map scans on hot paths.
11. Do not introduce lock contention that would break real-time performance; do not casually change the granularity of existing mutexes.
12. Do not enable commented-out or default-disabled `decay`, `frontier_extraction_en`, or `unk_inflation_en` branches on your own initiative.

After modifying the map core, at minimum run static checks within the scope permitted by the user, for example:

```bash
grep -RIn "mapSliding\|slideAllMap\|resetCell\|resetOneCell\|ORIGIN_AT_CORNER\|occupancy_buffer_\|l_occ\|l_free" include/ src/
```

If a build is needed, you must first request user confirmation.

---

## 7. ESDF / 2D Projection Modification Rules

When involving `ESDFMap`, `Field2D`, `reduceMinZ`, `queryCell2D`, `buildField2D`, you must comply:

1. Distinguish 3D ESDF from 2D projection: ESDF is a signed distance, and 2D is a min-over-z reduction.
2. In `distance_buffer`, occupied is negative and free is positive; do not invert the sign.
3. Do not rewrite the Felzenszwalb three-pass EDT and sign merging, unless the user explicitly requests it.
4. `ESDFMap::resetLocalMap()` does not clear `distance_buffer`; outside the update box the values are stale; all queries must first confirm they are within the update box.
5. In `buildField2D()`, `origin` is the cell corner, while `getUpdatedBbox()` returns the cell center; you must retain the half-cell offset.
6. The z sampling range of `queryCell2D()` = ESDF update box ∩ (`cur_odom_.z() + [projection.z_min, projection.z_max]`).
7. When modifying `projection.z_min` / `z_max`, you must simultaneously check `esdf.local_update_box.z`.
8. `Field2D::version()` is the publish gate; do not bypass it.
9. `projection.enable` only controls whether computation happens; publishers are created according to `visualization.enable`; do not confuse the two.
10. `output_esdf` is one of two choices: `false` publishes a 2D occupancy grid, `true` publishes a 2D distance field point cloud.
11. Before optimizing projection-layer latency, you must first confirm whether the bottleneck is sampling, ESDF queries, or publishing.
12. Do not introduce high-frequency logs that would break real-time performance.

After ESDF / projection modifications, at minimum run static checks:

```bash
grep -RIn "updateESDF3D\|getUpdatedBbox\|queryCell2D\|buildField2D\|reduceMinZ\|Field2D\|projection\|esdf_resolution" include/ src/ config/
```

You must obtain user permission before building.

---

## 8. Probability Update / Ray Casting Modification Rules

When involving `RayCaster`, `raycastProcess`, hit/miss updates, decay, you must comply:

1. Do not change the point cloud input topic, odom topic, or message types, unless the user explicitly requests it.
2. Do not casually change callback frequency, QoS, callback groups, or the premise that the entry point uses `MultiThreadedExecutor`.
3. `p_hit` / `p_miss` / `p_occ` / `p_free` / `l_*` are a set of coupled physical quantities; you cannot change one alone without checking the thresholds.
4. `batch_update_size` controls frame accumulation; increasing it adds latency; the current default is 1, do not increase it without reason.
5. `ray_range`, `raycasting.local_update_box`, `virtual_ground_height` / `virtual_ceil_height` are strongly related to near-obstacle handling.
6. When modifying decay, you must clarify the relationship among `keep_time` / `clear_time` / the active list.
7. Decay timestamps must be `double` seconds; they must not degrade to float.
8. For dynamic obstacle clearing, prioritize checking decay and active maintenance; do not blindly tune hit/miss.
9. Do not print high-frequency detailed logs in callbacks.
10. When modifying point cloud processing, you must confirm that the frame, stamp, and topic used downstream remain unchanged.

After probability update / ray modifications, at minimum run static checks:

```bash
grep -RIn "raycastProcess\|p_hit\|p_miss\|l_occ\|l_free\|batch_update_size\|decay\|applyDecay\|local_update_box\|virtual_ground" include/ src/ config/
```

You must obtain user permission before building.

---

## 9. ROGMap / Map Modification Rules

When involving ROGMap, ProjectionLayer, ESDF, occupancy grid, decay, cell classification, you must comply:

1. Distinguish occupancy, ESDF, projection, inflate, and active window.
2. When modifying decay, you must clarify the relationship among hit/miss/decay.
3. For dynamic obstacle clearing, prioritize checking decay and active maintenance; do not blindly tune hit/miss.
4. Before optimizing projection-layer latency, you must first confirm whether the bottleneck is traversal, neighborhood, memory access, or communication.
5. Cell type classification must keep the semantics of `KNOWN_FREE` / `OCCUPIED` / `UNKNOWN` / `OUT_OF_MAP` stable.
6. Do not casually change map resolution, frame_id, or map_size.
7. Do not add useless debug logs.
8. Parameter loading logic must be clear; do not retain meaningless fallbacks, unless the user requests it.
9. When modifying decay, if the user requests "keep within min, decay to free at max", you must not introduce an extra redundant decay_time concept.

After ROGMap modifications, at minimum run static checks:

```bash
grep -RIn "decay\|hit\|miss\|active\|projection\|esdf\|occupancy" include/ src/ config/
```

You must obtain user permission before building.

---

## 10. ROS 2 Wrapper / Publishing Pipeline Modification Rules

When involving `rog_map_ros2.hpp`, `publishProj2D`, `publishESDF`, callback groups, you must comply:

1. `ROGMapROS` is a header-only class; after modification, all entry points that include it must be checked together.
2. The current build defines `USE_ROS2`, and `rog_map_ros1.hpp` is entirely wrapped in macros and not part of the current compilation; do not modify only one side and assume both are consistent.
3. Do not change existing topic names, message types, frame_id, or stamp semantics, unless the user explicitly requests it.
4. Subscription QoS is `best_effort / keep_last(1) / volatile`, and publication QoS is `reliable / keep_last(1) / volatile`; explain the impact before modifying.
5. odom / cloud / update timer / viz timer belong to separate `MutuallyExclusive` callback groups; the entry node must use a `MultiThreadedExecutor`.
6. `updateCallback` is a 1 ms timer responsible for mapping and synchronous publishing; do not add blocking operations inside the callback.
7. The version gating of `publishProj2D()` / `publishESDF()` is "publish one frame per generated frame"; do not change it back to repeated timer-based publishing.
8. Whether publishers are created is controlled by `visualization.enable`; you must check for null before use.
9. `frame_id` only labels the message; rog_map does not perform TF transforms; do not assume it matches the actual odom frame.
10. `pub_odom_tf` is disabled by default to avoid conflicting with FAST-LIO's TF.
11. Do not modify the launch composition, QoS, timers, or callback groups on your own initiative.

After ROS 2 wrapper modifications, at minimum run static checks:

```bash
grep -RIn "create_publisher\|create_subscription\|create_wall_timer\|CallbackGroup\|publishProj2D\|publishESDF\|frame_id\|pub_qos\|QoS" include/ src/ Apps/ launch/
```

You must obtain user permission before building.

---

## 11. Launch / Build Modification Rules

When involving launch, the entry node, CMake, compile macros, you must comply:

1. Confirm whether the node is started by `launch/rog_map.launch.py`, and the resolution path of `config_name`.
2. The entry point `Apps/rog_map_node.cpp` reads the config via `ROOT_DIR + "config/" + config_name`, independent of install.
3. `config_name` is just a filename; do not pass an absolute path or stuff parameters outside launch.
4. When modifying launch, you must confirm that parameter names are consistent with `declare_parameter` in `Apps/rog_map_node.cpp`.
5. The current `CMakeLists.txt` defines `-DUSE_ROS2` and `-DORIGIN_AT_CORNER`; do not switch them casually.
6. `src/*.cpp` and `include/*.h(.hpp/.cpp)` are globbed into the static library via `GLOB_RECURSE`; when adding files, make sure they are not compiled in multiple times.
7. Entry points under `Apps/` must be `add_executable` separately; do not put them in `src/`.
8. Compile options include `-Werror=unused-variable` / `-Werror=return-type`; new code must remain warning-free.
9. The ROS 1 / ROS 2 backup build files under `ros/` are not the currently active path; confirm the user's intent before modifying them.
10. Do not replace the official launch or build method on your own initiative, unless the user explicitly requests it.

After launch / build modifications, at minimum run static checks:

```bash
grep -RIn "config_name\|declare_parameter\|add_definitions\|USE_ROS2\|ORIGIN_AT_CORNER\|GLOB_RECURSE\|add_executable" launch/ Apps/ CMakeLists.txt ros/
```

You must obtain user permission before building.

---

## 12. Parameter Modification Rules

When involving yaml, the `Config` loader, or default values, you must comply:

1. Do not retain meaningless fallbacks if the user explicitly requests that a parameter must be configured.
2. Parameter names must match the yaml; the keys of the `Config` loader must correspond to `config/rog_map.yaml`.
3. When deleting a parameter, you must delete the reading, default value, documentation, and yaml entry.
4. When modifying a default value, you must explain the reason.
5. Changes to already-validated mapping parameters must be written into the record file.
6. Do not casually turn hardcoding into parameters, unless the user explicitly requests it.
7. Do not casually remove existing parameter compatibility, unless the user explicitly requests it.
8. New parameters must update both `LoadParam` in `config.hpp` and `config/rog_map.yaml`; do not modify only one side.
9. `resolution`, `inflation_resolution`, and `esdf_resolution` have a conversion relationship; they cannot be adjusted in isolation.
10. When modifying `projection.z_min` / `z_max`, you must check `esdf.local_update_box.z`; when modifying `output_esdf`, you must explain the change in published topics.

---

## 13. ROS Topic / Message Interface Modification Rules

When involving topics, frames, stamps, message types, or publish switches, you must comply:

1. First confirm the message type, frame_id, and stamp semantics, then change publications or subscriptions.
2. Maintain compatibility with old topics, unless the user explicitly requests otherwise.
3. When modifying message fields or publish switches, you must synchronize:
   - The publisher
   - The subscriber and downstream consumers
   - launch / yaml switches
   - Documentation and records
4. Do not modify only the publisher without modifying the subscriber.
5. Do not modify only the subscriber without checking downstream.
6. Do not modify only the topic name without modifying yaml and downstream configuration.
7. Modifications to QoS / frame / stamp must be written into the record file.
8. New interface integration is recommended to be staged:
   - Publish and record first
   - Then connect downstream
   - Finally modify the usage logic

---

## 14. Static Checks and Command Restrictions

Prefer running:

```bash
git status
git diff
grep -RIn "<keyword>" .
rg "<keyword>"
find . -name "*.yaml" -o -name "*.py"
python3 - <<'PY'
# static parsing script
PY
```

XML checks may use:

```bash
python3 - <<'PY'
import xml.etree.ElementTree as ET
from pathlib import Path
for f in Path(".").rglob("*.xml"):
    try:
        ET.parse(f)
        print("OK", f)
    except Exception as e:
        print("FAIL", f, e)
PY
```

YAML checks may use Python parsing, but must not trigger builds or code generation.
Python launch files may be syntax-checked with `ast.parse`, without generating bytecode or triggering runtime dependencies:

```bash
python3 - <<'PY'
import ast
from pathlib import Path
for f in Path("launch").rglob("*.py"):
    try:
        ast.parse(f.read_text(encoding="utf-8"))
        print("OK", f)
    except Exception as e:
        print("FAIL", f, e)
PY
```

Do not run build commands before obtaining user permission:

```bash
colcon build
colcon build --packages-select rog_map
catkin build
catkin_make
cmake
make
ninja
cargo build
cargo check
npm run build
yarn build
```

Regardless of whether build permission is obtained, commit-type and version-control write operations are always forbidden:

```bash
git add
git commit
git commit --amend
git push
git tag
git merge
git rebase
git cherry-pick
git revert
git reset --hard
gh pr merge
gh release create
```

If the user explicitly allows a build, you must record after the build:

1. The build command.
2. Whether the build passed.
3. Key failure logs.
4. Whether it was caused by this modification.

---

## 15. Final Output Format

After each task is complete, output a result summary to the user; do not output writingplans-style plan descriptions or test plan descriptions:

```md
## Modification Summary

## Modified Files

## Behavior-Preservation Notes

## Intentionally Changed Behavior

## Check Results

## Refactor Record

## Unresolved Issues

## Final Result

PASS / NEEDS_FIX
```

If no build was executed, you must explicitly write:

```text
No build was executed: AGENTS.md prohibits running build commands without the user's explicit permission.
```

---

## 16. Summary of Prohibitions

Unless the user explicitly requests otherwise, it is forbidden to:

1. Perform large-scale refactoring.
2. Delete historical commented-out branches.
3. Modify multiple unrelated modules.
4. Modify already-validated mapping/publishing strategy.
5. Add complex new frameworks.
6. Add large amounts of debug output.
7. Modify topic / frame / QoS / message semantics.
8. Modify parameter default values.
9. Modify the launch composition.
10. State unverified inferences as established fact.
11. Execute a build without permission.
12. Delete still-reusable validation logic under the name of "cleanup".
13. Expand a single-module task into a full-repository refactor.
14. Modify behavior priorities without recording it.
15. Use writingplans or similar plan-description tools.
16. Execute any `git add` / `git commit` / `git push` / merge / tag / release or other commit-type operations.

---

## 17. Optional Internal Phased Working Method

For complex tasks, you may split them into phases internally, but you must not use writingplans to output lengthy plan descriptions:

```text
Step 1: Responsibility boundaries and leftover cleanup
Step 2: Data structures / config fields
Step 3: Probability update / ray / inflation integration
Step 4: ESDF / 2D projection integration
Step 5: ROS publishing / exception handling
Step 6: Audit and cleanup
```

Phase splitting is only used to control modification risk.
Once the user and Agent have discussed clearly, modify the code directly; after completion, provide the summary, check results, and risk description.

---

## 18. Known Project Preferences

User preferences:

1. Minimal changes.
2. Few new variables, functions, classes.
3. No wholesale refactoring.
4. No useless debugging additions.
5. Analyze the problem first, then list constraints, then give the approach, then give risks and acceptance criteria.
6. Use the Explorer → Modifier → Auditor workflow for complex tasks.
7. Must ask the user before building.
8. Output should clearly state which behaviors remain unchanged and which are intentionally changed.
9. Mapping behavior is based on the current `config/rog_map.yaml` and validated code paths; do not redesign based on theory.
10. Modifications to ROGMap, ESDF, 2D projection, and point cloud callbacks must preserve real-time performance and communication pipeline stability.
11. Do not use writingplans for plan descriptions, refactor plan descriptions, or test plan descriptions.
12. Any commit-type operation is forbidden; the Agent only modifies working-tree files and does not stage, commit, or push.
