# Blockly across the fleet — strategy

**Status (2026-12-01):** TurboPi's Blockly track is built, merged to `main` on all three repos, and in real classroom-hardware use. §9 below is the current punch list. The rest of this doc (written 2026-11-09, before any of §9 existed) is the original strategy and still describes the multi-robot plan accurately — only its "what exists today" (§1) is now out of date.
**Date:** 2026-11-09 (strategy), updated 2026-12-01 (§9 status)

## 1. What actually exists today

Only two branches anywhere in the fleet mention Blockly, and both are the same PoC, built and parked on 2026-10-11 — **not merged, not enabled for students**:

- `MataTurboPi@feature/blockly-poc` — block catalogue (`common/lib/blocks/`: `manifest.json`, `blocks.json`, `generators.js`, `toolbox.json`) and a runtime helper (`common/lib/blocks_runtime.py`) that wraps `student_robot_v2` (`start()` / `blk(id)` / `finish()`). ~25 blocks. No `.blocks.json` lesson templates were actually authored — milestone M6 ("Lessons") in `docs/blockly_build_plan.md` was never started.
- `robot_ops_web@feature/blockly-poc` — vendored Blockly 13.3.0, a `/blocks` page, run/stop/save routes, a subprocess runner with master-stop integration, and the "stop all robots" wiring. This got further than M0–M5 of the plan: page, catalogue serving and saving all work; "Lessons" and "Class sync" (Phase 2) are not started.

So: **TurboPi only, PoC-depth, not production, not lesson-integrated.** `MataTonyPi`, `MataSpiderPi`, and `MataMentorPi` have no Blockly code at all. There is no local `MasterPi` repo, and `robot_ops_web`'s `armpi_pro` profile is an empty placeholder package — ArmPi has no `student_robot`-style library to generate blocks against yet.

## 2. The reason this generalizes: two things are already shared

This matters more than anything else in this doc, because it means multi-robot Blockly is **not** a redesign — it's running the same pattern four more times.

**a) `robot_ops_web` already serves every robot type from one codebase.** `backend/robots/__init__.py` has a profile registry keyed by `ROBOT_TYPE` (`turbopi`, `spiderpi`, `tonypi`, plus a `generic` fallback and a reserved `armpi_pro` stub). Nav items, admin cards, and master-mode behaviour already branch per profile. The PoC's `/blocks` page, run/save routes and master-stop hook were built inside this same app — they just weren't yet made profile-aware (they assume TurboPi's library layout and stop sequence).

**b) Every robot repo already has its own `student_robot_vN` library with a parallel shape.** TurboPi has `student_robot_v2.py`, TonyPi has `student_robot_v2.py`, SpiderPi has `student_robot_v1.py` *and* `student_robot_v2.py`, MentorPi has `student_robot_v3.py`. These are the existing Jupyter-lesson API — `myRobot.move`, `.eyes`, `.sound`, sensors, etc. — already built per robot to a consistent-ish naming convention. Blockly's entire design principle (from `docs/blockly_blocks_plan.md`, carried over unchanged below) is: **a block is a declarative template that emits one line of `myRobot.*` Python; the runtime just calls the existing library.** Because that library already exists per robot, each robot only needs its own *catalogue*, not a new abstraction layer.

What does **not** exist yet: ArmPi has no `student_robot` library here (only a reserved vendor-wrapping stub), and there's no MasterPi repo in this workspace at all. Blockly can't be built against a Python API that doesn't exist — that's a prerequisite, not a Blockly task. Confirm with whoever owns those two products whether such a library exists elsewhere before promising them a timeline.

## 3. Architecture: one pattern, four (or two, for now) implementations

Keep the PoC's core design unchanged — it doesn't need to change to generalize:

```
<robot repo>/common/lib/blocks/        # catalogue: manifest.json, blocks.json, generators.js, toolbox.json
<robot repo>/common/lib/blocks_runtime.py   # start()/blk(id)/finish(), friendly errors, built on THAT repo's student_robot_vN
<robot repo>/lessons/lessonNN/level_N/*.blocks.json   # lesson templates, same bundle/sync path as notebooks

robot_ops_web (shared app, profile-driven)
  backend/robots/<profile>/            # already exists for turbopi/spiderpi/tonypi; add blocks-specific fields here
  backend/routes/blocks.py             # already mostly generic: reads catalogue path + stop sequence from the active profile
  backend/services/blocks_runner.py    # master-stop sequence needs a per-profile step list (wheels vs legs vs arm)
```

Split every block catalogue into two layers, same split Blockly naturally gives you:

- **Core category (shared vocabulary, same block *names* everywhere):** move/turn/stop, wait, say, beep/sound, loops, logic, variables, math, a generic "distance sensor" block where the robot has one. Write this once conceptually; each robot repo still has its own `blocks.json`/`generators.js` copy (there's no shared Python/JS package across these repos today), but the TurboPi set is the template to copy and adapt — don't redesign it per robot.
- **Robot-specific categories:** TurboPi keeps claw grab/place/ready and camera vision/gesture blocks. TonyPi needs action-group/gait blocks (`play_action("wave")`-style, matching `action_group_lib.py`) and head blocks. SpiderPi needs leg-gait and arm blocks (`student_spider.py`, `arm_lib.py`). MentorPi, if it's added, would need lidar/SLAM/autodrive blocks — that's a materially bigger lift than the others (its API surface is the largest of the four: `slam_lib`, `navigation_lib`, `multi_robot_lib`).

The runtime pattern (`start()` / `blk(id)` / `finish()`, `\x1eBLK` trace markers, `None`-safe sensor wrapping, friendly-error mapping) is robot-agnostic *behaviour* — port the TurboPi `blocks_runtime.py` almost line-for-line into each repo, swapping only the `start()` call to that repo's own robot constructor (mirrors what `lesson_header.py` already does per robot).

On the `robot_ops_web` side, the real per-robot work is narrower than it looks:
- Catalogue route: read `common/lib/blocks/manifest.json` from whichever lesson bundle synced — already path-based, just needs to stop assuming TurboPi's layout.
- Master stop: the kill-everything-then-`allstop()` sequence is TurboPi-specific (ROS `ros_move`, ROS-domain motors). SpiderPi/TonyPi/MentorPi each need their own equivalent "stop whatever could move the motors" step — check what each already uses for its existing e-stop / "stop all robots" command in `robot-console` today and reuse that, don't invent a new one.
- Nav + `BLOCKS_ENABLED`: already a per-robot `.env` flag pattern; extend the same flag to each profile.

## 4. Lesson strategy — don't convert all ~67 Jupyter lessons

Current lesson counts: TurboPi 18, TonyPi 16, SpiderPi 13, MentorPi 20. Converting every one to blocks is the wrong goal — some lessons exist specifically to teach Python syntax, and a 1:1 port would just be redundant content to maintain twice.

Instead, treat Blockly as **an additional level inside existing lessons**, which is exactly what `robot-console`'s data model already supports without any console changes:

- `robot-console/services/lessons.py` already has a `level_kind` concept (`option` / `level` / `demo`) for picking between variants of a lesson. Add `"blocks"` as another `level_kind` value. **The teacher's lesson-type picker in `robot-console` needs zero redesign** — it already renders whatever levels/options a lesson declares; it just gains one more kind to show, matching the TurboPi build plan's explicit scope decision ("No changes to lesson selection in robot-console").
- On the student side, `robot_ops_web`'s lesson-open routing was already designed (not built) to dispatch on file kind: `.ipynb` → Jupyter, `.blocks.json` → `/blocks?file=…`. That's the only piece of "lesson type" logic that needs building, and it's robot-agnostic once built.
- **Tier lessons, don't blanket-convert them:** pick the first third of each robot's curriculum — move/turn, sensors, sound, simple sequencing/loops, the stuff that's about *robot concepts* rather than *Python syntax* — and give those a blocks level. Leave advanced/project lessons (vision pipelines, SLAM, multi-step claw routines) Python-only; that's where real text-coding skill-building belongs, and it's also where blocks would need the biggest, ugliest custom-block surface for the least pedagogical payoff.
- **Reuse content, don't rewrite it:** each Jupyter lesson's existing markdown cells are already the step-by-step instructions. Authoring a blocks level = extracting that markdown into the `*.blocks.json` steps array (TurboPi's `lesson_schema.json` already defines this shape) plus picking a per-step toolbox subset — not writing new pedagogy.

## 5. Teacher / student flow — confirms the user's model, no new design needed

- **Teacher (`robot-console`):** picks a lesson and a level, same UI as today, once "blocks" is a valid `level_kind`. No visibility into block contents is required for v1; Phase 2 of the original plan already scoped a read-only "view a student's blocks" console feature (S8) as a later nice-to-have, not a blocker.
- **Student (`robot_ops_web`, the "code pad"):** opens the assigned lesson; if it's a blocks level, lands on `/blocks?lesson=…` instead of Jupyter, with per-step palette, starter blocks, Run/Stop, and autosave into the same workspace-sync path notebooks already use. This is already built for TurboPi in the PoC branch (M1–M5) and just needs M6 (lesson templates) finished, then the same shape ported per robot.

## 6. Rollout order

1. **Finish TurboPi first, all the way.** Build M6 (lesson templates — at least 3–4 real blocks levels ported from early TurboPi lessons) and M7 (PoC review), then Phase 2 (class sync hardening) from `docs/blockly_build_plan.md`. Don't fork effort across four robots before one of them has been through a real class. The sync and master-stop reliability work is the risky part, not the block catalogue — proving it once is cheaper than debugging it in four repos at once.
2. **Port to SpiderPi next.** It's the most different movement model (legs, not wheels) and the best stress test of whether "core" blocks really stay robot-agnostic. Build `common/lib/blocks/` there against `student_robot_v2`/`student_spider`, port `blocks_runtime.py`, add SpiderPi's stop sequence to `robot_ops_web`, author 3–4 blocks levels from its 13 existing lessons.
3. **Port to TonyPi.** Action-group/gait blocks are the main new category; otherwise same steps as step 2.
4. **MentorPi, if wanted** — flagged by the user's "all the Pi robots" but not explicitly named; it's already in the fleet and already has `student_robot_v3`, so it's a candidate, but its lesson surface (SLAM, lidar, multi-robot) is the largest and least "beginner block" shaped of the four. Treat as lower priority than SpiderPi/TonyPi unless there's a specific class need.
5. **ArmPi and MasterPi are blocked on a prerequisite, not sequencing.** Neither has a `student_robot`-style library in this workspace. Before scheduling Blockly work for either, confirm (a) whether that product is actually in classroom use, and (b) whether an equivalent student library exists elsewhere or needs to be built from scratch — that's a bigger project than Blockly itself.

## 7. Open decisions

1. **Shared code vs. copy-per-repo.** These are separate git repos with no shared Python/JS package pipeline today (lesson code is already duplicated per robot, e.g. each has its own `lesson_header.py`). Default: copy-and-adapt the TurboPi `blocks_runtime.py`/generator-interpreter pattern into each repo, same as existing convention. Flag if you'd rather stand up a shared internal package — bigger upfront cost, less drift later.
2. **Who owns cross-repo consistency** of the "core" block vocabulary (so "move forward" means the same reading-level thing on a SpiderPi and a TurboPi) — one person/workstream reviewing each new catalogue against TurboPi's, or independent per-robot authoring.
3. **MasterPi/ArmPi scope** — confirm whether these are real near-term targets before they're in a rollout plan at all.

## 8. Implementation checklist — TurboPi, SpiderPi, TonyPi

This is the concrete task list for the three robots actually in scope now, plus the two integration points the PoC never reached: `robot_ops_web` saving block work up to `robot-classroom` (the cloud class store), and the simulator.

### 8.1 Per-robot repo work (`MataTurboPi` done as PoC; `MataSpiderPi`, `MataTonyPi` net-new)

For each robot repo:
- [ ] `common/lib/blocks/manifest.json`, `blocks.json`, `generators.js`, `toolbox.json` — port TurboPi's catalogue structure; keep the **core** block set (move/turn/stop, wait, say, beep, loops/logic/variables) with the same block *names*, swap the generator's emitted Python to that robot's own `student_robot_vN` calls (SpiderPi: `student_robot_v2.py`/`student_spider.py`; TonyPi: `student_robot_v2.py` + `action_group_lib.py` for gaits). Add the robot-specific category (SpiderPi: legs/arm; TonyPi: action groups/head).
- [ ] `common/lib/blocks_runtime.py` — port near-verbatim (`start()`/`blk(id)`/`finish()`, friendly-error wrapper, `None`-safe sensor wrapping), only changing the `start()` call to that repo's own robot constructor, same pattern `lesson_header.py` already follows per robot.
- [ ] `common/tests/test_blocks_catalogue.py`, `test_blocks_runtime.py` — copy TurboPi's test shape: every block has a generator, every generator output `compile()`s, golden-layout tests, fake-robot runtime tests.
- [ ] `lessons/lessonNN/level_1/*.blocks.json` — at least 2–3 blocks levels per robot, authored from the "tiered, early lessons only" list in §4, reusing each lesson's existing notebook markdown as step instructions.

### 8.2 `robot_ops_web` — generalize the PoC off TurboPi-only assumptions

- [ ] Catalogue route (`GET /api/blocks/catalogue`) — stop assuming TurboPi's `common/lib` layout; resolve from whichever profile is active (`ROBOT_TYPE` → `backend/robots/<profile>/`), same lesson-cache-then-`/opt/robot/common/lib` preference order already used.
- [ ] Master-stop sequence (`services/blocks_runner.py` / `services/commands.py`) — the kill-then-`allstop()` sequence is TurboPi's ROS/wheel motors; SpiderPi and TonyPi need their own "stop whatever could move" step. Reuse each robot's existing **stop all robots** mechanism already wired into `robot-console` rather than inventing a new one per robot.
- [ ] `backend/robots/spiderpi/__init__.py`, `backend/robots/tonypi/__init__.py` — add `blocks` nav item + `BLOCKS_ENABLED` flag, matching `turbopi/__init__.py`.
- [ ] `lessons.js` / `lessons.html` current-lesson card — branch "Open in Jupyter" vs **"Open in Blockly"** on the `entry` file extension (`.ipynb` vs `.blocks.json`), per the mockup from earlier in this session. Same branch in the backend's `/api/lesson/open` handler — skip the `svc_op("jupyter", "start")` call for blocks lessons.
- [ ] `/blocks` page step-runner (M6, never built) — instructions panel (Markdown) + Next/Back + per-step toolbox + locked starter blocks + hint + `show_python`, reading a `.blocks.json`'s `steps[]`. Build once, robot-agnostic — it only renders whatever catalogue/template the active robot served.
- [ ] Saving (M5 pattern, already built for TurboPi) — applies unchanged to SpiderPi/TonyPi once their catalogues exist: atomic write, `.blocks_history/`, same workspace path a notebook would use, `.blocks_run` excluded from sync.

### 8.3 `robot-classroom` — saving block work to the cloud class store

Good news: **no schema change needed.** `backend/models/workspace.py`'s `Workspace` row is just a `student_id` + `lesson_id` + `storage_path` pointer to a directory — it doesn't know or care whether that directory holds `.ipynb` or `.blocks.json` files. A block lesson's workspace is seeded, synced, and restored through the exact same path as a notebook workspace today (`workspace_service.py`: `seed_workspace_from_lesson`, `copy_shared_library_tree`, the `/workspaces/{id}/sync` route).

What actually needs checking/building:
- [ ] `seed_workspace_from_lesson` — confirm it copies a `.blocks.json` entry the same way it copies an `.ipynb` entry when materialising a new workspace (it's generic file-copy today, but verify nothing filters by extension).
- [ ] `should_skip_support_path` / sync filtering — add `.blocks_run/` and `.blocks_history/` to whatever list already excludes notebook checkpoint cruft (`ops_web` already does this locally per the PoC plan; `robot-classroom`'s mirror of the same workspace needs the same exclusion so history files don't bloat the cloud copy).
- [ ] This is exactly the Phase 2 "class sync" work the original build plan scoped (S0–S8) and gated student release on — it was never started. Treat finishing it as a precondition for any of the three robots going to real students, not just TurboPi.

### 8.4 `robot-console` — per-class lesson track preference (not built)

Raised 2026-12-01: teachers need to set, per class, whether that class defaults to the Python/Jupyter lesson track or the Blockly track — not just pick individual lessons, which is all `robot-console` supports today.

**Confirmed gap:** `services/classes.py` stores classes as plain dicts in `classes.json`; lesson selection is per-lesson/per-level (the `level_kind` — option/level/demo — discussed in §4) with no class-wide track field at all.

**The pattern to copy already exists in the same file.** `services/classes.py:143`, `_set_class_preferred_robot_type(class_code, preferred_robot_type)` — loads classes under `_CLASSES_LOCK`, sets one field on the matching class dict, saves. A `lesson_track` field (`"python"` / `"blocks"`) is the same shape: same lock, same load-mutate-save, same kind of admin route and UI control `preferred_robot_type` already has.

- [ ] `services/classes.py` — add `_set_class_lesson_track(class_code, lesson_track)`, mirroring `_set_class_preferred_robot_type`.
- [ ] Admin route + UI control for it, next to wherever `preferred_robot_type` is set today.
- [ ] Decide what it actually gates: at minimum, it should bias which level `robot_ops_web` shows as the default "Open" target (teacher-assigned card and the browsable "All lessons" grid) when a lesson has both a `.ipynb` and a `.blocks.json` level for the same content — on top of, not instead of, the per-level `kind` flag from §4. A class set to "blocks" shouldn't have to click past the Python level every time a lesson offers both.
- [ ] Not a hard gate on its own (a class track doesn't need to *block* opening the other track) unless a teacher control for that is wanted later — start as a default/bias, decide separately if it should become a lock.

### 8.5 Simulator — flagged for later, not scoped yet

`robot-simulator` (its own repo, "extracted from robot-classroom") already runs a browser-based simulator for `mataturbopi` and `mataspiderpi` (not yet TonyPi), and `robot-classroom/backend/services/workspace_service.py` already has simulator plumbing — `build_student_sim_runtime_root`, `build_student_sim_state_path`, `build_v2_sim_state_path`, `bundled_simulator_root(robot_type)`. This matters for Blockly because of §3's core design point: a block only ever emits `myRobot.*` Python. **If the simulator's per-robot-type model implements the same `student_robot_vN` method surface the real hardware does, a generated block program should run against the simulator with no changes to the catalogue or runtime at all** — only `blocks_runner.py`'s `start()` call would need to target the simulator backend instead of the real robot process.

Not scoped or built. Marking it here as the integration point to come back to once the simulator's TurboPi/SpiderPi method surface is confirmed to match `student_robot_v2`'s — and once TonyPi is added to `robot-simulator` at all.

## 9. Current status (2026-12-01) — what's done, what's left

### 9.1 Done — TurboPi, merged to `main`, all tests passing

- **Editor:** M6 step-runner built (instructions panel, Next/Back, per-step toolbox, locked starter blocks, hints, per-step `show_python`), plus Save/Reset buttons and free-play persistence that didn't exist before.
- **Dashboard:** camera card always visible with a blank placeholder until a frame arrives (was appearing/disappearing); distance readout decoupled from the camera fetch (was going blank on any camera hiccup); in-page colour calibration (click a camera pixel, fill a selected block) so calibrating no longer requires leaving for the Vision page.
- **Catalogue additions:** `text_print`, `camera_look_down`, `camera_show_picture`, `sensor_hand_move_is`, five more eye colours. `catalogue_version` at 4.
- **Lessons:** 10, 11, 12, 13, 18 each have a second "(Blocks)" level alongside their notebook, authored from each lesson's own README. Lesson 18 is a simplified reaction game, not the notebook's full adversarial match (no random/variable blocks in the catalogue yet).
- **Lesson routing:** both the teacher-assigned card and the browsable grid detect `.blocks.json` and show an "Open in Blockly" button; the grid now shows **both** Jupyter and Blockly buttons when a lesson has both kinds of level (was only ever showing the first level in the array).
- **`robot-console`:** confirmed a teacher can already assign any Blockly level with zero console changes (the level picker is generic); added a per-class "Preferred tool" bias so the Level dropdown defaults toward a class's usual track.
- **Ops:** `BLOCKS_ENABLED` is a normal per-robot flag (dropped the "staff-only PoC" framing/wording); a blocks-catalogue health check is folded into `/api/health/robot`.
- **Two real bugs found and fixed via actual hardware use** (not caught by any test beforehand): a stale cache-bust version string meant a browser never picked up new `lessons.js`/`blocks.js` after a deploy; the new lesson templates' folder names didn't match their own level ids, so `robot_ops_web`'s path builder 404'd them as `template_not_found`. Both now have regression guards.
- **Cross-robot sync for block work, both sides.** `.blocks_run/` and `.blocks_history/` added to the sync exclusion list in `robot_ops_web` (`_should_sync_workspace_member`) AND in `robot-classroom` (`build_portal_workspace_zip`, which independently duplicates the same filter — same gap, found and fixed in both places) — same role `.ipynb_checkpoints` already plays for notebooks in both. Confirmed by test in both repos that a student's actual saved work (`.blocks_progress.json`, `freeplay.blocks.json`) already rides the same no-`.ipynb`-filtering zip path notebooks use, with the scratch/history dirs no longer tagging along. `seed_workspace_from_lesson` (template seeding, not student-work sync) checked too — already generic, no fix needed there.
- **"Browse my previous Blockly work."** New `GET /api/blocks/my-work` + a card on the Backups page: every lesson (plus free-play) a student has saved progress for, newest first, human titles, one click back in. Linked from the Blocks page topbar too.
- **Classroom Phase 2 items audited, not all needed code changes.** Identity normalisation (`canonical_student_key`) and the timestamp gate (`store_student_snapshot`) are both content-agnostic by design — neither inspects file paths/extensions, so both already cover block files with zero changes needed. "Class stop-and-hold" (S7) was checked and confirmed to **not exist for any lesson type**, not just Blockly — `robot-console` only has `allstop_all()` (stop motors), no hold/prevent-restart. That's a real new feature to build later, not a classroom bug to fix now.
- **SpiderPi and TonyPi: started (§8.1).** Both have a real, tested core catalogue now — `common/lib/blocks/` (manifest/blocks/toolbox/generators, ported unchanged where generic) + `blocks_runtime.py`, built against each robot's own `student_robot_v2`, not TurboPi's aliases:
  - **SpiderPi** — `myRobot.body`/`.lights`/`.sound`/`.speech`/`.distance`. Move blocks take `seconds` (no `speed` param — SpiderPi's `body.forward()` doesn't have one). Distance sensor *raises* on failure rather than returning `None`. 27 tests, one sample lesson (Lesson 1, Level 1 Blocks).
  - **TonyPi** — `myRobot.motion`/`.head`/`.emotion`/`.voice`/`.sensors`. A humanoid that walks by playing action-group recordings, so move blocks take a `steps` count, not a duration. Its ToF distance sensor returns millimetres and the sentinel `-1` (never `None`, never raises) — handled as its own case, not glossed over. 24 tests, one sample lesson (Lesson 1, Level 1 Blocks).
  - Both are **core sets only** (move/turn/stop, wait, one colour/expression block, say, distance, note) — arm, vision-with-direction, action-group variety, and navigation blocks are a deliberate follow-up per robot, same as the plan always said.
- **`robot_ops_web` generalized for real, not just in theory (§8.2).** Three genuine TurboPi-only hardcodes found and fixed: `blocks_templates.py`'s format check only accepted the literal string `"turbopi-blocks-lesson"` (would have rejected SpiderPi's and TonyPi's templates outright) — now accepts any `*-blocks-lesson` tag; neither SpiderPi's nor TonyPi's profile had `"blocks"` in `nav_items` at all (not hidden — *absent*, so `BLOCKS_ENABLED=1` would have been a silent no-op with no way to reach the page) — added to both. The catalogue route itself (`blocks_catalogue.py`) and the master-stop motor sequence (`_stop_motors()`) were checked and are **already profile-aware** — the former just reads whatever's synced generically, the latter already branches on `ROBOT_TYPE` for the TurboPi-specific ROS path and falls back to a generic shell stop for everything else (pre-dates Blockly, already used by the existing non-Blockly "stop all robots").

### 9.2 Left to do

- **Finish verifying on hardware — still open, now for three robots.** None of this session's fixes (folder-name, cross-robot sync, browse-work, SpiderPi/TonyPi catalogues, the nav-item/format-check fixes) have been confirmed live on real hardware yet — that now includes a real SpiderPi and a real TonyPi, not just TurboPi.
- **SpiderPi / TonyPi lesson content.** Only one sample lesson each so far (both "Lesson 1"). The tiered-conversion approach from §4 (pick the early/concept lessons, not every lesson) still applies — hasn't been done for either robot's full curriculum yet.
- **SpiderPi / TonyPi robot-specific block categories.** Arm (SpiderPi), action-group variety beyond two moves, vision-with-direction (both), navigation (TonyPi) — explicitly deferred, not forgotten.
- **Phase 2 — class sync to `robot-classroom` (§8.3).** The sync-filter half (what's excluded from the zip) is done on both sides. What's NOT done: `store_student_snapshot`'s versioning behavior has never actually been *exercised* with block-file content end-to-end (only reasoned about — it's content-agnostic by design, confirmed by reading, not by a real block-file round trip test); stale-robot handling (RC7.3/RC7.6) was reasoned about as content-agnostic the same way, also not freshly tested.
- **Class stop-and-hold (S7).** Doesn't exist for any lesson type. A real feature to design and build, not a fix.
- **ArmPi / MasterPi.** Still blocked on a prerequisite outside this work: neither has a `student_robot`-style library in this workspace.
- **Simulator (§8.5).** Not scoped. Now also not scoped for SpiderPi/TonyPi specifically (the simulator repo only runs TurboPi/SpiderPi models today, no TonyPi at all).
- **Remaining TurboPi lessons.** 14–17, 20, and the line-tracking/object-detection/pose-detection lessons discussed earlier were never built — only the agreed "keep" curriculum (10, 11, 12, 13, 18) got Blocks versions.
- **Full rock-paper-scissors (Lesson 18).** Needs random-choice and variable blocks in the catalogue before the robot can pick its own counter-move — currently a reaction game, by design, not a bug.
- **Teacher visibility into student blocks (console-side, read-only view).** Not built — was S8 in the original Phase 2 plan. Scoped in §10.
- **Event/parallel programming model** (the Edison-style "when sensor triggered" discussion from earlier). Explicitly out of scope unless revisited — current model is strictly linear, one script per Run.

## 10. Scope: teacher view of a student's blocks work (S8, not started)

Checked first, same as the lesson-track work: `robot-console` already has a student-work backup system (`services/student_work.py`) — zip snapshots per student with version history, already including whatever's in a student's workspace, block files included, since nothing filters by extension there. What's genuinely missing is any **browser-facing** way to look inside one of those zips — today a teacher can only download the whole zip (`/api/student/work/download`, `/api/student/work/versions` — both robot-token-gated, machine-to-machine, no UI). Build order, cheap-first:

### 10.1 Tier 1 — show the saved blocks file as text (small)

- [ ] A new teacher-facing (login-gated, not robot-token-gated) route in `robot-console`: given class/student/lesson (or free-play), open their latest (or a chosen version's) zip, pull out the matching `.blocks.json` / `.blocks_progress.json`, and show it.
- [ ] **Regenerate readable Python, don't just dump JSON.** Right now `blocks_files.py`'s `save()` only ever persists the raw Blockly serialization — the generated Python only exists transiently client-side before a Run, never saved. Two ways to get a readable artifact server-side; pick one:
  - (a) Have `blocks.js` also send its already-computed `generatePython()` output alongside the JSON on every `PUT /api/blocks/file`, and have `blocks_files.py` write it as a sibling `.py` purely for human reading (not used by the runtime) — cheapest, one small change in each of two files.
  - (b) Reimplement the declarative-template substitution (`generators.js`'s logic) in Python against `blocks.json`'s own templates, so `robot-console` can regenerate it server-side from any saved JSON without needing ops_web to have changed anything. More self-contained, more code.
  - Recommend (a) — it's a few lines, and it also means a teacher opening a student's *current* (not-yet-synced-to-console) blocks file always has a matching, trustworthy Python snapshot, not a best-effort regeneration.
- [ ] Render that saved Python (and/or the lesson title/step it was on, from the progress JSON) as plain text on a new `robot-console` page — reuse whatever template the existing student-work/backups UI already has for "here's a file," if one exists.

### 10.2 Tier 2 — render it as actual blocks, read-only (bigger, do only if asked for)

- [ ] Vendor Blockly into `robot-console` (copy the same pinned `backend/static/vendor/blockly/` files `robot_ops_web` already carries — same version, so a vendored-core-block regression test like the one added to `robot_ops_web` this session should come along too).
- [ ] A read-only page: load the catalogue (from wherever `robot-console` already reads lesson/library content for that robot type), `Blockly.inject(..., {readOnly: true})`, no toolbox, load the student's saved JSON into it.
- [ ] Decide whether this needs the catalogue's *generators* at all (probably not — read-only rendering only needs the block *definitions*, not the Python templates) — if so, this tier doesn't need item 10.1(a)/(b) to exist first.

### 10.3 Open question

Whether this reads from the **most recent sync'd backup** only (simplest — matches what the teacher already sees for notebook versions) or needs a **live** look at whatever's currently on the robot, unsynced (bigger — would need a new ops_web→console pull path). Default to the former unless a teacher specifically asks for "what are they doing right now."
