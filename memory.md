# Project Memory

Persistent context for work in `robot_ws`. Read and update this file according to
the `Project Memory` section in [AGENTS.md](AGENTS.md). This is a concise record
of material events, not a transcript or a replacement for project specifications.

## Context References

- [README.md](README.md): product concept, current development stage, environment,
  and entry points for building and checking the project.
- [Project constitution](.specify/memory/constitution.md): architectural principles
  and project constraints.
- [Baseline specification](specs/001-robot-description-baseline/spec.md),
  [plan](specs/001-robot-description-baseline/plan.md), and
  [tasks](specs/001-robot-description-baseline/tasks.md): baseline requirements,
  implementation approach, and task tracking.
- [Package README](src/robot_description/README.md): robot model, ROS interfaces,
  validation procedures, and limitations.

## Entry Format

```markdown
### YYYY-MM-DD — Event type: short title
- Event: what changed, was decided, or was learned.
- Reason: why this matters for future work.
- Evidence: relevant files, explicit user decision, or commands and actual results.
- Limitations / next steps: unverified behavior, blockers, or remaining work; use
  "None" when there is nothing to record.
```

Dates use Europe/Moscow. Add events below in chronological order. Earlier events
describe what was known at the time; check later entries and current source files
before relying on them.

## Event Log

### 2026-11-09 — Context: starting point from existing documentation
- Event: README.md describes a compact tracked companion robot developed with
  ROS 2 Jazzy and Gazebo Harmonic on Ubuntu 24.04 in WSL2/WSLg. The current baseline
  has fixed track envelopes and a passive head pitch joint; locomotion, head
  actuation, sensors, and physical hardware integration remain future work.
  Cyclone DDS is the documented project middleware default.
- Reason: preserve an entry point for future sessions without treating planned
  capabilities as implemented behavior.
- Evidence: README.md, read on 2026-11-09. The README also records a successful
  Cyclone DDS simulation check on 2026-11-06; that is a historical documented
  result, not a fresh verification in this session.
- Limitations / next steps: this entry summarizes documentation; it does not
  independently verify runtime behavior. Consult current source and specifications
  before changing or claiming capabilities.

### 2026-11-09 — Decision: keep project memory in the repository
- Event: the user requested `memory.md` and a rule for recording events. Created
  this file and added reading and recording instructions to AGENTS.md.
- Reason: retain useful decisions, findings, verification evidence, and unfinished
  work across project sessions.
- Evidence: explicit user request in this chat; memory.md and the `Project Memory`
  section of AGENTS.md.
- Limitations / next steps: recording is an agent workflow instruction, not a
  background logger. Verification of this documentation change is pending and
  will be recorded as a separate event after the checks run.

### 2026-11-09 — Verification: project memory documentation
- Event: reviewed memory.md and the AGENTS.md addition for the reading rule,
  material-event triggers, entry format, evidence requirements, and preservation
  of prior entries. The project fast checks passed.
- Reason: verify the documentation change and record actual check results for
  future sessions; this resolves the pending verification in the preceding entry.
- Evidence: `git diff --check` passed. `./scripts/check.sh` ran in WSL Ubuntu-24.04
  using `rmw_cyclonedds_cpp` and returned exit code 0: URDF-to-SDF conversion,
  build, and test-registration checks passed; colcon reported 10 tests, 0 errors,
  0 failures, and 0 skipped. That total includes CTest wrapper results, as described
  in README.md; it is not a count of distinct robot behaviors.
- Limitations / next steps: the default fast check excludes Gazebo; simulation
  and physical hardware were not exercised in this session. No runtime code was
  changed. Future sessions must follow AGENTS.md to maintain this memory.

### 2026-11-14 — Specification: head pitch control draft
- Event: created `specs/001-head-control/spec.md` and its requirements-quality
  checklist; selected that directory in `.specify/feature.json`. Retained the
  existing `codex/001-head-control` branch and the explicitly requested directory
  name despite the existing baseline feature sharing prefix `001`.
- Reason: define physical head movement, upward-positive operator angles,
  actual-state feedback, joint constraints, and verification before implementation.
- Evidence: current URDF uses +Y pitch with limits ±0.610865 rad, effort 0.5 N·m,
  velocity 1 rad/s; positive raw joint rotation points forward +X downward.
  Existing `/joint_states` and head TF provide feedback; the head is passive.
  Package README notes the featureless sphere cannot visibly prove pitch and
  existing smoke checks exclude settling/stability tolerances. Draft maps each
  acceptance criterion to a verification level and preserves raw feedback semantics.
- Verification: template resolved through `.specify/scripts/bash/resolve-template.sh`;
  mandatory sections, active feature JSON, and exactly three clarification markers
  verified. No `.specify/extensions.yml` exists, so pre/post hooks were skipped.
  `./scripts/check.sh` returned 0: 10 reported tests, 0 errors/failures/skips
  (includes CTest wrappers). `git diff --check` passed before this memory entry.
- Limitations / next steps: draft awaits user decisions on invalid-input/lifecycle
  policy, timing/hold criterion, and measurable body stability; checklist deliberately
  leaves related items unchecked. Resolve before planning. No runtime implementation,
  Gazebo run, hardware check, or independent implementation review was performed.

### 2026-11-14 — Decision: head control acceptance policies confirmed
- Event: user answered all three pending questions: reject out-of-range and
  non-finite targets, start neutral, retain the last valid target while running;
  no speed guarantee with bounded verification; compare body movement against
  an identical no-command simulation. Updated FR-004–006 and the clarification
  record; all 16 requirements-quality checklist items now pass.
- Reason: replaces the unresolved policies in the preceding draft entry with
  explicit user decisions and makes the specification ready for planning.
- Evidence: user answers in this chat; `specs/001-head-control/spec.md` and
  `checklists/requirements.md`. Structural validation confirms 10 functional
  requirements, no remaining clarification markers, and 16 checked quality items.
- Limitations / next steps: `$speckit-plan` must define the ROS interface contract,
  bounded test procedure, and reproducible body/reference comparison before code.
  Fast checks passed as recorded above; runtime head-control behavior remains
  unimplemented and unverified. No simulation or hardware validation was run.

### 2026-11-15 — Planning: head pitch control design
- Event: generated `specs/001-head-control/plan.md`, `research.md`, `data-model.md`,
  `contracts/ros-interfaces.md`, and `quickstart.md` on `codex/001-head-control`.
  Chose native Gazebo force PID with URDF-derived ±effort saturation and a separate
  `robot_head` ROS policy adapter: upward-positive radian target/actual, preserved
  raw JointState/TF, latest valid target, measured-state feedback and slew reference.
- Reason: define interfaces, subsystem ownership and every acceptance verification
  before implementation without introducing controller-manager infrastructure.
- Evidence: read-only research found installed gz-sim8 8.11.0, physics7 7.6.0,
  available native plugin, and preserved URDF constraints on SDF conversion. Fixed
  reduction makes the simulated head parent `base_footprint`; independent pose
  measurement must account for that. Pinned primary sources linked in research.md.
  Research agent's design consistency check found no blocking contradiction;
  incorporated caveat that ROS acceptance does not identify Gazebo actuation step.
- Verification: `./scripts/check.sh` returned 0: 10 reported tests, 0 errors,
  failures or skips (includes wrappers); fast mode excludes Gazebo. Five design
  artifacts and required plan sections present, no unresolved template placeholders;
  `git diff --check` passed. No `.specify/extensions.yml`, so no pre/post hooks.
- Limitations / next steps: planning only; runtime code unchanged. `$speckit-tasks`
  is next. Tune PID and prove actual motion/limits and strict paired body stability
  in implementation; reference comparison may reveal reaction/solver effects and
  must not acquire arbitrary tolerance. Reuse baseline 60s wall observation/10s
  cleanup budgets. No head-control simulation, hardware check, or independent
  completed-feature reviewer assessment has been performed.

### 2026-11-15 — Task generation: head pitch implementation breakdown
- Event: generated `specs/001-head-control/tasks.md` from the current spec, plan,
  research, data model, ROS contract and quickstart. All 36 tasks remain unchecked:
  US1 physical aiming 10, US2 measured feedback 5, US3 limits/lifecycle 7, shared
  setup/foundation/final gates 14. Thirteen tasks identify conditional parallel
  opportunities with file/dependency boundaries; no agents were spawned.
- Reason: make implementation executable in story increments with tests before
  behavior, explicit dependency order, AC-01–11 / FR-001–010 coverage, paired
  no-command body verification and independent completed-feature review gates.
- Evidence: setup-tasks.sh resolved the active feature and template; validation
  confirmed 36 sequential IDs, unchecked checklist syntax, paths, correct story
  labels, required phases and no unresolved placeholders/trailing whitespace.
  `git diff --check` passed. No extensions.yml exists, so pre/post hooks skipped.
- Limitations / next steps: documentation only; no runtime tests or simulation were
  rerun for task generation and no implementation task is complete. Optional
  `$speckit-analyze` can check cross-artifact consistency before `$speckit-implement`.
  PID dynamics, physical limits and strict body comparison remain unverified;
  failed/unrepeatable comparison must be diagnosed without invented slack.

### 2026-11-16 — Analysis: head control artifacts before implementation
- Event: analyzed spec.md, plan.md, tasks.md, supporting ROS contract and
  constitution via speckit-analyze. Found I1 (HIGH): whole-run body-pose maxima
  from spawn can mask later head-induced motion below an earlier settling peak;
  I2 (MEDIUM): neutral reset on clock rewind is defined in plan/contract/tasks
  without an explicit exception in the specification's last-valid-target policy;
  U1 (MEDIUM): observation budget is bounded but transition/phase stopping rules
  are insufficiently explicit to reproduce post-arrival overshoot coverage.
- Reason: nominal requirement/task coverage does not establish that the chosen
  measurements prove the requested behavior. Address I1 before implementation;
  align reset policy and define deterministic observation endpoints as well.
- Evidence: plan.md:190–213 and tasks.md:T012/T018 (I1); spec.md:128–135,
  plan.md:131–135 and contracts/ros-interfaces.md:68–69 (I2); plan.md:168–177
  (U1). All 15 FR/SC requirements have associated work among 36 unchecked tasks;
  no zero-coverage requirements, unmapped tasks or definite constitution conflicts
  identified. No extension hooks configured; prerequisite command succeeded.
- Limitations / next steps: analysis, not runtime verification; no tests or Gazebo
  run performed. Spec, plan, tasks and contracts were not edited, and no report
  file was created. This memory entry is required by AGENTS.md despite the skill's
  read-only default. Remediation edits need a follow-up user instruction under
  the analysis workflow; rerun analysis after changes before implementation.

### 2026-11-17 — Scope correction: simplify head-control verification
- Event: user explicitly clarified that only head angle relative to the main
  body must be measured, and requested simpler tests. This supersedes the
  2026-11-14 no-command body-reference choice and the world-stability portions
  of the 2026-11-15 plan/tasks and 2026-11-16 I1 finding.
- Reason: earlier interpretation added ground-relative body-stability behavior
  beyond the intended joint-control task. Actual simulated head joint position
  directly measures head rotation relative to the body.
- Changes: updated spec, plan, research, data model, ROS contract, quickstart,
  requirements checklist and tasks under `specs/001-head-control/`. Reuse the
  existing Gazebo JointStatePublisher/ROS bridge; convert actual q to operator
  pitch -q. Removed PosePublisher/world-pose reconstruction, paired neutral runs,
  body maxima and synchronized replay. Removed three obsolete tasks and
  renumbered remaining 33 unchecked tasks (US1 9, US2 5, US3 7, shared 12).
- Verification: documentation validation passed for sequential task IDs/references,
  story counts, all 11 acceptance criteria and 15 FR/SC items, and whitespace.
  `git diff --check` passed. No runtime code or tests exist for this feature yet;
  no ROS/Gazebo/hardware tests were run for this documentation-only change.
- Limitations / next steps: targets 0/+15/-15 degrees and reversals retain ±2-degree
  accuracy and original URDF limits. I1 no longer applies. U1 now uses first fresh
  in-band measured sample per target; final neutral arrival ends aiming without
  an added hold requirement. Separate I2 clock-reset policy alignment remains open
  and is flagged in plan/research/checklist; this edit does not resolve it.

### 2026-11-17 — Decision: continuous hold and clock-reset test restart
- Event: user specified that the affected test should restart on clock reset,
  and each expected head angle must remain in its allowed band for 3 seconds
  before passing. Updated spec, plan, tasks, research, data model, ROS contract,
  quickstart and requirements checklist under `specs/001-head-control/`.
- Reason: replaces first-in-band-sample acceptance from the preceding entry and
  resolves the remaining I2/U1 policy/procedure inconsistencies in the documents.
- Contract: use actual body-relative head pitch within ±2 degrees for 3 continuous
  simulation seconds; out-of-band/invalid samples clear the hold, pauses/stale
  feedback cannot advance it. Reset invalidates/discards the current attempt and
  restarts only that affected test from fresh setup. Original finite case budget
  (derived from existing phase budgets) is shared across attempts; exhaustion
  fails rather than looping or passing. Fresh controller startup remains neutral;
  a timestamp rewind alone does not overwrite the running controller's target.
- Evidence: explicit user decision in this chat. Documentation validation passed:
  33 sequential unchecked tasks/references, all 11 ACs and 15 FR/SC items, aligned
  hold/reset rules in seven design documents, all 16 quality checklist items
  reviewed, and `git diff --check`. Tasks include short/exact holds, band exit and
  re-entry, paused/stale feedback, reset during movement/hold and retry exhaustion.
- Limitations / next steps: documentation/design only; no ROS/Gazebo/hardware
  verification or runtime implementation performed. Earlier I1 is superseded by
  simplified scope; I2/U1 now have aligned decisions, not executed test evidence.
  The task list remains entirely pending implementation and required review.

### 2026-11-17 — Re-analysis: head-control artifacts aligned
- Event: reran speckit-analyze after the user-approved scope, hold and reset
  clarifications. No actionable inconsistencies, ambiguities, material duplication,
  zero-coverage requirements or definite constitution conflicts identified.
- Reason: confirms that the previously reported I1/I2/U1 findings are resolved
  at specification/design/task level before implementation; this is not evidence
  of implemented or working head control.
- Evidence: prerequisite command succeeded; reviewed spec, plan, all 33 unchecked
  tasks, constitution and supporting data/ROS contract. All 15 FR/SC requirements
  have associated work (100% task association), with all 11 ACs mapped. Documents
  agree on actual body-relative joint pitch, ±2 degrees for 3 continuous simulation
  seconds, hold restart on band exit, invalidation/fresh affected-test restart on
  clock reset, and original finite budget shared across attempts. No pre/post
  extension hooks configured. Core artifact hashes remained unchanged by analysis.
- Limitations / next steps: only this mandatory project-memory entry was appended;
  no feature artifact/remediation edits, report file, runtime tests or simulation.
  Proceed to `$speckit-implement`; required actual fast/full checks, reset/hold
  negative tests and independent reviewer remain pending implementation tasks.

### 2026-11-17 — Implementation progress: head adapter and initial physical tests
- Event: added robot_head package, pure URDF/policy/model generation, ROS target/
  accepted/actual adapter, force-PID configuration, composed launch and optional
  baseline model-file override. Existing raw joint/TF contracts retained. Added
  policy/interface/hold/reset tests and initial isolated Gazebo acceptance suite.
- Evidence: 24 initial policy cases passed after missing-module red tests; hold
  tests observed four red cases then 28 green policy cases. Combined focused
  policy/ROS/description suite most recently passed 39 cases. Initial physical
  seven-target/reversal test passed all >=3-second holds and measured position/
  velocity limits. Real reset-during-travel and reset-during-hold cases passed,
  each INVALIDATED then fresh PASS with cleanup. See feature verification.md.
- Finding/workaround: integer zero in a test Float64 publisher caused native abort,
  leaving one owned simulation and allowing later domain cross-talk. Verified its
  ownership before cleanup; converted outgoing test targets to float. A launch
  assertion used private substitutions incorrectly; fixed its observation method.
- Limitations / next steps: boundary/negative reruns, remaining lifecycle evidence,
  documentation, final fast/full gates and independent reviewer are still pending.
  rosdep is unavailable on PATH; no hardware tested. Do not declare completion.

### 2026-11-17 — Verification progress: full head-control gates passed
- Event: completed the new head package and isolated Gazebo scenarios, updated
  runner registration and reproduction docs, and requested independent reviewer
  `head_control_review`. Thirty of 33 implementation tasks are marked complete;
  review/fixes/final record remain pending.
- Evidence: `./scripts/check.sh` passed with 56 reported results; `--full` passed
  with 66, 0 errors/failures/skips (counts include CTest wrappers). Seven unique
  physical reports cover seven-target 3s holds, travel/partial-hold reset restarts,
  boundaries/rejection/recovery, publisher loss, nonzero adapter shutdown, passive
  actuator/missing-feedback negative proofs and SIGTERM/early-exit cleanup.
  GUI-mode launch and neutral >=3s hold passed; logs/reports in verification.md.
- Reason: actual simulation evidence is available for independent completion
  assessment instead of relying only on build/static tests.
- Limitations / next steps: reviewer pending; no completion claim yet. rosdep CLI
  unavailable (sudo not passwordless); declared ROS packages resolved with ament
  and both packages build/run. Applied torque is not independently measured;
  verified native force-PID saturation/configured constraints. No hardware tested;
  GUI rendering appearance was not visually inspected. Preserve unrelated AGENTS.md.

### 2026-11-18 — Review corrections: hold continuity and feedback provenance
- Event: independent reviewer requested two important corrections: hold verifier
  could retain time through invalid duplicate/missing observations; public actual
  was compared only with target at completion, not measured raw state in motion.
  Corrected both and root package documentation/status wording. See review.md.
- Evidence: added red regressions then36 policy/helper cases passed. Hold now
  validates before duplicate suppression and clears on source gaps larger than
  installed world physics-step period (1ms, matching observed publisher cadence).
  Public actual/raw pairs now carry receipt ordering/source stamps and are checked
  and persisted throughout movement. Added live stream-interruption recovery and
  corrupted actual negative tests. Reviewer independently reproduced helper fixes
  and accepted source corrections, including a valid-control cadence correction
  to ensure angle-negative tests isolate angle errors rather than missing data.
- Reason: valid nominal traces alone did not prove verifier robustness; prevent
  false passes under invalid/missing or target-echo measurements.
- Limitations / next steps: corrected fast gate passed59 results; full corrected
  gate and final scoped reviewer evidence assessment are running/pending. No
  completion claim yet. Existing rosdep/torque/hardware/visual limits still apply.

### 2026-11-18 — Verification: corrected release gates and retained evidence
- Event: final corrected fast gate passed64 reported results and full gate passed84,
  with0 errors/failures/skips;17 head physical cases allPASS. Retained final reports,
  raw/public/source metadata, attempts, xUnit and logs under
  `log/head_control_validation/release-2026-11-18/` (ignored build evidence).
- Reason: independent review uncovered verifier gaps; final evidence must prove
  corrected behavior rather than reuse the earlier nominal pass or purged tmp data.
- Corrections: derive hold continuity from installed physics step, handle invalid
  duplicates/gaps, correlate source-ordered feedback within DDS clock epochs,
  freeze/drain audit queues before matching, restart only affected cases under
  original budgets, and split long sequences into independent transition cases.
  Same ±2-degree/3-second user criteria; controller/public interfaces unchanged.
- Evidence: `fast.log`, `full.log`, `summary.json` and copied physical artifacts in
  retained directory. Two targeted drain/isolated-echo cases passed33.33s. Reviewer
  accepted scoped source fixes; final retained-evidence audit still pending.
- Limitations / next steps: complete final reviewer verdict and task bookkeeping.
  Prior failed/interrupted runs are retained as such in verification.md. rosdep
  unavailable: installed dependencies/build/runtime checked instead. No hardware,
  independent applied-torque measurement or visual rendering inspection claimed.

### 2026-11-18 — Completion: simulated head pitch control independently accepted
- Event: completed all33 head-control tasks and final documentation. robot_head
  accepts upward-positive ROS target radians and exposes actual pitch relative
  to the body using the existing head_pitch_joint. Native force PID uses original
  URDF constraints; raw JointState/TF and passive baseline launch remain compatible.
- Evidence: final `./scripts/check.sh` PASS64 reported results and `--full` PASS84,
  0 errors/failures/skips;17 physical cases. Independent reviewer accepted source
  and audited21 >=3s holds in±2degrees with1ms maximum sample gap,103,583 causal
  actual/raw associations, limits, invalidated→fresh reset attempts and cleanup.
  Accepted trace maxima |q|0.5883029280rad, |v|0.4748671193rad/s. Current GUI-mode
  launch/neutral hold/feedback verification also PASS. `git diff --check` passed.
- Reason: actual retained simulation evidence plus resolved independent findings
  establish completion rather than merely a successful build or nominal first run.
- Artifacts: specs/001-head-control/verification.md and review.md; durable ignored
  evidence in log/head_control_validation/release-2026-11-18/ (including GUI/xUnit).
  Earlier failed/interrupted verification attempts remain identified in the record.
- Limitations / next steps: no hardware, independent applied-actuator torque or
  visual rendering inspection performed. Force saturation/configuration and actual
  joint position/velocity are verified. rosdep CLI unavailable; validated installed
  dependencies with ament/Python imports and build/runtime instead. No remaining
  blocking or non-blocking code finding. Work remains uncommitted on the existing
  feature branch; unrelated pre-existing AGENTS.md edits preserved. Launch/reproduce
  via src/robot_head/README.md. No required implementation work remains.


### 2026-11-22 — Hardware selection / MG90S specification lookup
- User identified MG90S as the planned head actuator, after finding current head motion too fast. No new target speed has been chosen and no controller setting was changed.
- Manufacturer documentation checked: https://towerpro.com.tw/product/mg90s-3/ lists 13.4 g, 22.8 x 12.2 x 28.5 mm, stall torque 1.8 kgf cm at 4.8 V (about 0.1765 N m), operating speed 0.10 s/60 degrees at 4.8 V (600 degrees/s), and 0.08 s/60 degrees at 6.0 V. Voltage information is inconsistent: operating-voltage field says 4.8 V, while speed/torque rows use 6.0/6.6 V. Confirm the exact supplied unit before specifying an upper supply voltage. Manufacturer page does not establish current draw, angular accuracy, or a calibrated pulse-to-angle range.
- Repository evidence: src/robot_head/config/head_control.yaml reference_speed_scale=0.5 and src/robot_description/urdf/robot.urdf velocity=1 rad/s give a commanded reference limit of 0.5 rad/s (28.6 degrees/s). URDF effort=0.5 N m exceeds the documented MG90S 4.8 V stall torque; existing Gazebo actuation is not a validated hardware servo model.
- Limitations / next steps: documentation lookup only; hardware speed, load capacity, supply current and +/-2 degree accuracy remain unmeasured. Hardware-informed speed/torque changes require a separate implementation decision. No runtime code changed or tests rerun.


### 2026-11-22 — Decision / implementation: MG90S simulation settings
- User requested MG90S settings and explicitly selected 10 degrees/s desired motion (15 degrees in about 1.5 seconds). This resolves the speed decision left open in the preceding lookup event.
- Changed robot_head/config/head_control.yaml reference_speed_scale from 0.5 to 0.17453292519943295, retaining the URDF 1 rad/s limit. Changed robot_description/urdf/robot.urdf head effort ceiling from 0.5 to 0.1765 N m, rounded down from the manufacturer's 4.8 V stall rating. Geometry, position range, PID gains and ROS contracts retained. Package READMEs and specs/001-head-control spec/plan/tasks record the adjustment and simulation/hardware distinctions.
- Evidence: torque regression first failed against 0.5 N m; both new configured-motion direction cases first failed against the old 0.5 rad/s reference. After adjustment all 43 policy cases passed; ./scripts/check.sh passed 66 reported results, zero errors/failures/skips. Independent head_control_review source review found no blocker. git diff --check passed (existing line-ending warnings only).
- Limitations / next steps: full Gazebo suite is still running; current changed-setting simulation acceptance is not yet complete. Reference timing is not a physical arrival guarantee. No hardware driver, acceleration profile, measured continuous-duty torque or real-servo verification was added. This is a small configuration follow-up (T034-T036), not a new subsystem.


### 2026-11-22 — Verification / review: MG90S follow-up accepted for simulation
- Completed T036: ./scripts/check.sh PASS66 reported results and --full PASS86, zero errors/failures/skips; 17 unique head physical cases. Counts include six CTest wrappers. Durable logs, xUnit, reports and traces retained in log/head_control_validation/mg90s-2026-11-22/; pytest current aliases excluded from case counts.
- Independent head_control_review accepted source and evidence with no outstanding findings: 21 continuous >=3-second holds within +/-2 degrees, max sample gap1ms; 122,335 exact/ordered/causal actual/raw associations; reset retries and cleanup passed. Accepted trace maxima approximately |q|0.588303 rad and |v|0.206939 rad/s (11.9 degrees/s), within the retained URDF bounds.
- Important distinction: user-selected 10 degrees/s is commanded reference slew, not a strict actual-speed cap; measured tracking briefly exceeds it. Documented in specs/001-head-control/verification.md and review.md. Updated source paths from preceding entry are src/robot_head/config/head_control.yaml and src/robot_description/urdf/robot.urdf.
- Limitations / next steps: simulation configuration follow-up complete; no hardware/PWM driver, acceleration profile, calibrated electromechanical model, continuous-duty validation, independently measured applied torque or new GUI visual inspection. Existing unrelated edits preserved; work remains uncommitted.


### 2026-11-22 — Commit preparation: task 001 head control
- User explicitly requested a descriptive commit of all task 001 changes. Prepared the robot_head package, description integration/MG90S joint settings, tests, check runner, Spec Kit artifacts, READMEs, ignore rules and this memory for one local commit on codex/001-head-control, titled "Implement task 001 head pitch control in Gazebo".
- Fresh pre-commit ./scripts/check.sh passed66 reported results with zero errors/failures/skips. Full simulation evidence remains the reviewed unchanged-source 86-result/17-case MG90S run recorded above; no extra simulation run was required for this commit-only request. Retained the fresh log as log/head_control_validation/mg90s-2026-11-22/precommit-fast.log.
- Preserved and excluded the separate pre-existing AGENTS.md Project Memory edit. Generated logs/build outputs remain ignored. Commit description covers ROS target/actual semantics, limits/lifecycle, 10 degrees/s reference, 0.1765 N m ceiling, validation and simulation-only limitations. No push, merge or remote publication was requested.
- Staged-content audit exposed four trailing spaces in the previously untracked historical verification record (not covered by earlier tracked-only diff checks); removed those spaces without changing recorded results. Runtime sources were unchanged.


### 2026-11-22 — Commit: task 001 locally recorded
- Created the authorized task 001 commit on codex/001-head-control with title "Implement task 001 head pitch control in Gazebo" and a detailed behavior/settings/verification description. The commit contains 34 task-related files, including source, tests, specifications, documentation and project memory.
- Evidence: successful git commit and git log confirmation; final worktree audit leaves only the preserved pre-existing AGENTS.md edit. The fresh 66-result pre-commit gate and earlier reviewed full 86-result simulation gate are recorded above. Staged whitespace check passed after the four documentation spaces were removed.
- Scope / next steps: local commit only; no push or merge. Hardware limitations remain unchanged. This completion entry is included in the same commit through amendment of the just-created local commit.

### 2026-11-23 — Specification: moving tracks and simulated gearmotors
- Event: created specs/002-moving-tracks/spec.md and its requirements checklist on the existing 002-moving-tracks branch. Selected this feature in .specify/feature.json. The user confirmed that movement continues until stop or expiry. The draft assumes two motors share each front sprocket, the rear rollers are passive, and turns use counter-rotating tracks.
- Reason: define observable chassis motion, command lifecycle, and loaded-motor behavior before designing the drive interface or changing the fixed track model.
- Evidence: the attached CGM 12-N20VA-08200E speed and torque table labels 150 as reduction. The column lists 52/30 rpm at 3 V and 105/60 rpm at 6 V (no-load/rated), with 0.5 and 1.0 kgf·cm rated torque per motor. The current URDF and robot_description README show fixed track envelopes with no drive interface. Verified 10 mapped acceptance cases, 8 requirements, 4 success criteria, 16 checklist items, active feature selection, reference points, and whitespace. Git diff --check passed. No Spec Kit extension hooks configured.
- Limitations / next steps: planning must define the ROS 2 drive contract and simulation fixtures. The installed supply, gearbox and sprocket coupling remain unverified. This phase produced requirements and verification procedures. Executable track tests, Gazebo runs, and hardware measurements are pending.

### 2026-11-23 — Planning: effort-driven track simulator and ROS contract
- Event: generated plan.md, research.md, data-model.md, contracts/ros2-drive.md and quickstart.md under specs/002-moving-tracks. Planned typed continuous ROS commands, simulation-time expiry, a front effort-driven four-contact approximation with passive rears, and a two-point motor model for each voltage. Existing baseline and head-only entry points stay available. The planned drive launch uses the passive baseline head.
- Reason: turn the approved motion behavior into an interface and a verifiable Gazebo design without assuming a motor SKU or ideal shaft speed.
- Evidence: inspected the existing launch, world, URDF and test runner. Local Jazzy includes Gazebo Sim 8 vendor headers and CMake, DART and rclcpp. rosidl_default_generators is available in apt metadata and missing from the installed environment. Model conversion uses the canonical base_footprint chassis. Verified all five artifacts, local links, motor-point calculations and the verification mapping for 10 ACs, 8 FRs and 4 SCs. Spec Kit prerequisites and git diff --check passed. No extension hooks configured.
- Limitations / next steps: task generation, dependency resolution, executable code and tests, fixture calibration, runtime qualification and reviewer acceptance are pending. The planned rollers approximate track contact. The installed motor voltage and physical coupling still need measurement.

### 2026-12-01 — Task generation: Moving Tracks implementation and checks
- Event: generated specs/002-moving-tracks/tasks.md for the existing Moving Tracks specification and plan. Ordered 32 unchecked tasks across setup, foundations, the three user stories, and project qualification. The first simulation checkpoint covers steering and movement. Qualification also requires stop and expiry checks, loaded-motor checks, and independent review.
- Reason: provides implementable steps and evidence requirements for continuous command handling, the effort-driven Gazebo model, and the two motor profiles.
- Evidence: Spec Kit setup and prerequisite checks resolved the feature directory. Verified all 32 IDs, file paths and story labels (7 drive, 6 stop/recovery, 5 motor load), eight local links, and traceability for 10 acceptance scenarios, 8 requirements and 4 success criteria. No extension hooks configured.
- Limitations / next steps: this phase generated the task list. No runtime tests, Gazebo runs, or dependency changes were performed. Implementation and review remain pending.

### 2026-12-01 — Analysis: Moving Tracks contract and verification gaps
- Event: cross-checked the specification, plan, tasks, contracts, validation guide and constitution. All 32 tasks have a role, and all 10 acceptance scenarios, 8 functional requirements and 4 success criteria have task coverage.
- Findings: the plan gates drive on valid shaft observations, while the ROS state contract requires actual measurements on every unpaused step without defining unavailable values. This leaves failure behavior and its verification unresolved under constitution principle 5. The accepted timeout range can exceed the ROS Time wire range. The guide leaves the scope of best-effort telemetry gap failures unclear. The plan puts the motor bench before contact qualification, while the task order places it afterward. The core red-test instruction also precedes its test registration.
- Evidence: specs/002-moving-tracks/plan.md, contracts/ros2-drive.md, quickstart.md and tasks.md; Jazzy builtin_interfaces/msg/Time.msg declares int32 seconds. Spec Kit prerequisites passed, no extension hooks configured, and the spec, plan and task hashes matched before and after the review.
- Limitations / next steps: analysis only. Resolve the feedback and expiry contract gaps before implementation and align the verification steps. No feature documents or runtime code were edited and no runtime tests were run.

### 2026-12-01 — Remediation: Moving Tracks analysis findings resolved
- Event: the user approved remediation of C1, I1, A1, I2 and I3 from the preceding analysis. Updated the Moving Tracks spec, plan, data model, ROS contract, validation guide, checklist and tasks. Feedback loss removes both efforts while expiry advances; measurement validity is explicit, and recovery resumes only an unexpired command. Enforced the planned ROS wire-range boundary with checked deadline arithmetic and explicit out-of-range behavior. Separated contiguous Gazebo assertions from best-effort ROS observations.
- Reason: resolve failure handling and verification before implementation. The core suite is now registered before its required failing run, and the standalone shaft bench precedes chassis qualification.
- Evidence: the follow-up audit passed all five finding checks across the seven saved documents. Verified 34 sequential unchecked tasks, 22 local links and complete mapping for the original 10 acceptance scenarios, 8 requirements and 4 success criteria. Spec Kit prerequisites passed and no extension hooks are configured.
- Limitations / next steps: implementation, project checks, actual Gazebo tests and independent implementation review are pending. This change is to the design and task list only.

### 2026-12-02 — Implementation progress: Moving Tracks core and simulation fixtures
- Event: added the drive package and message schemas, command policy, both motor profiles, generated model, launch entry point and Gazebo system. Initial Gazebo bench and ROS verification work started.
- Evidence: core behavior RED 16/17 before implementation and GREEN 17/17 plus registered CTest. Generated model tests passed 28 cases with real URDF-to-SDF conversion. Standalone Gazebo bench records RED/GREEN in log/track_drive_validation/motor_bench_{red,green}.xml. The existing baseline fast gate passed 66 results after restoring LF shell entry points.
- Workarounds: installed the ROSIDL generator dependency into ignored build/track_ros_dependencies without sudo. The extracted prefix needs the Jazzy setup and ROS_DISTRO=jazzy for the Rust generator. Existing Windows autocrlf affected two indexed executable files; restored their indexed LF content and added path-specific attributes. Initial system build exposed SDFormat's unsupported signed 64-bit Get type; switched to checked parsing of the existing integer element.
- Limitations / next steps: finish integrated builds, ROS and full Gazebo acceptance, run both project gates and obtain independent review. This entry records focused evidence only.

### 2026-12-02 — Verification progress: isolated drive tests and drivetrain inertia
- Event: integrated the ROS adapter, Gazebo plugin and drive launch. Initial fast project gate passed 119 reported results (112 individual cases). Initial headless run passed three cases and GUI launch pass covered forward/stop. The preliminary reviewer identified native ROS/Gazebo test isolation and evidence gaps; added domain/partition reservation, unique sample steps, and richer retained telemetry.
- Finding and correction: initial whole-robot tests measured propelling-speed overshoot at the existing 1 ms step. The paired motor slope has explicit integration inertia bound about 4.26e-5 kg m²; configured 4.3e-5 kg m² extra reflected front-shaft inertia, with baseline roller mass and steady-state torque curve preserved. New model case failed before the parameter and all 29 passed after it. Targeted physics rerun passed the paired speed ceiling and feedback interruption.
- Evidence: log/track_drive_validation/current and release-2026-12-02; initial/retest Gazebo console logs and inertia test stage logs in build/track_impl. Detailed failure history will go in verification.md.
- Limitations / next steps: initial physics failures are retained. Continue to verify stop/rest and reset assertions, and obtain resolution on unequal-load effect versus simulation timestep uncertainty. Rerun final gates and complete independent evidence review before declaring completion.

### 2026-12-03 — Qualification progress: drive accepted, project full retry
- Event: the independent reviewer accepted the Moving Tracks simulation implementation and evidence. The fast project gate passed 120 reported results (113 individual cases), all 21 drive physics and three headless launch cases passed during the full run, and the 21-case native suite passed again after stronger review assertions. GUI launch forward/stop also passed.
- Blocker: the parallel full project gate failed in the unchanged head-control suite. Three cases reported missing causal feedback provenance and one CTest wrapper reported the suite failure. The project total was 166 results, 0 errors, 4 failures, 0 skipped. The head controller and its tests have no content changes on this branch.
- Evidence: log/track_drive_validation/release-2026-12-02/fast.log, post-review-native/cases.xml, and parallel-first-run/{full.log,xunit/}. The failed records and reviewed drive traces remain retained.
- Next: a full retry is running with COLCON_DEFAULT_EXECUTOR=sequential to remove package-level simulator overlap. This tests a scheduling hypothesis and does not establish a failure cause yet. Final project gate and task completion are pending.

### 2026-12-03 — Qualification progress: serial cases passed, gate wrapper retry
- Event: the sequential full suite completed all package tests. The unchanged head suite passed all 17 simulation cases. A separate colcon test-result audit reported 166 results, zero errors, failures, or skips.
- Failure and correction: scripts/check.sh was edited while Bash was waiting for colcon. The running shell resumed at the wrong offset and failed before its own summary. Archived that run and started the final fast/full commands with the script fixed and its SHA-256 captured, to obtain an intact gate exit.
- Design decision: the full gate defaults to sequential package testing to avoid competing Gazebo suites and honors an explicit Colcon executor override. Fast scheduling is unchanged. The mocked executor probe was red against the previous default and then passed fast, full, and override cases. The observed sequential pass does not prove a specific cause for the initial parallel evidence failures.
- Evidence: log/track_drive_validation/release-2026-12-02/sequential-suite-first-run/{full.log,xunit/,result-summary.log}; bash -n scripts/check.sh and the executor probe passed. Final gate exit and closure are pending.

### 2026-12-03 — Completion: Moving Tracks implemented and qualified in simulation
- Event: closed all 34 tasks. The ROS 2 drive commands, continuous expiry and stop behavior, 3 V and 6 V motor curves, front paired drive, and observed Gazebo contact behavior are implemented. The independent reviewer accepted the final evidence after test isolation, association and coverage fixes.
- Evidence: final unmodified scripts/check.sh --fast and --full returned zero without an executor override. Fast reported 120 results (113 individual cases); full reported 166 (155 individual cases), zero errors/failures/skips. Drive alone passed 75 individual cases, including 21 Gazebo tests and three headless launch cases. The separate GUI launch case and three strengthened reviewer cases passed. Logs and xUnit are under log/track_drive_validation/release-2026-12-02/.
- Measured results: simulated shaft bench reproduced 52/41/30 rpm at 3 V and 105/82.5/60 rpm at 6 V for no, intermediate and rated load in both directions. Floor tests verified all four maneuvers at both profiles. The complete-robot stand test observed either loaded shaft falling from 7.868572 to 5.928978 rad/s at both timesteps.
- Limitations: no hardware, on-floor unequal-load magnitude, actual drivetrain inertia, or visual inspection of GUI rendering. The motor and roller contact models are simulation approximations. The branch contains uncommitted changes. Earlier failed gate and diagnostic evidence remains archived.

### 2026-12-03 — Publication: Moving Tracks pushed to the feature branch
- Event: the user authorized commits and push. Published design commit 61b35d8 and implementation commit 4a19ed5 to origin/002-moving-tracks and set it as the local upstream. A remote ref check matched the published implementation commit.
- Evidence: the pre-commit ./scripts/check.sh gate passed 120 reported results with zero errors, failures, or skips. The existing final full run passed 166 results and remains retained in log/track_drive_validation/release-2026-12-02/. Staged diff checks passed.
- Scope: AGENTS.md remained a separate local edit. This commit records the verified feature publication. No merge or pull request was made.

### 2026-12-07 — Specification: simulated head camera
- Event: created and selected [003-head-camera](specs/003-head-camera/spec.md) after the user requested the stationary-marker test method. Scoped qualification to the existing actuated-head simulation with the base stationary.
- Evidence: checked the active feature path, five acceptance scenarios, four requirements, three success criteria, both local document links and 16 completed specification checklist items. No extension hooks configured.
- Next: plan the optics, mount, time association and pixel uncertainty before implementing. No runtime, Gazebo or hardware tests were run for this specification.

### 2026-12-07 — Planning: head camera geometry and acceptance
- Event: created the [head-camera plan](specs/003-head-camera/plan.md), research, data model, ROS contract and validation guide. Chose a 46 mm forward mount, a 640 × 480 simulation camera, a surveyed 80 mm marker and exact capture-step head pose association so both image coordinates can be checked independently.
- Evidence: inspected model/launch sources and installed Gazebo/bridge versions. Analytical nominal marker center rows are 240 and approximately 396 at level and +15°. Checked five planning artifacts, 11 local links and coverage of five ACs, four FRs and three SCs. Spec Kit prerequisites passed and no hooks were configured.
- Next: generate tasks and implement on the active feature path. The current Git branch is 002-moving-tracks. Renderer sampling, ROS streams and pixel bounds still need runtime qualification. No project gate, camera simulation or hardware run was performed for planning.

### 2026-12-07 — Planning correction: camera bridge direction
- Clarified the contradictory wording in specs/003-head-camera/contracts/ros-camera.md. Image and CameraInfo each flow one way from Gazebo to ROS, consistent with the existing interface table. The planning rerun resolved the existing feature and verified five design documents, local references and all 12 specification identifiers. Runtime verification remains pending.

### 2026-12-07 — Task generation: head camera implementation and qualification
- Created [camera tasks](specs/003-head-camera/tasks.md) with 28 unchecked steps. The first milestone verifies the level image and calibrated marker position. The second verifies aiming, neutral return and an independently runnable out-of-view case.
- Spec Kit found the new tasks file. Checked IDs, checkbox format, story labels, paths, local links and coverage of all five acceptance scenarios, four requirements and three success criteria. No hooks configured. Camera implementation, project checks, rendered qualification and independent feature review remain pending.

### 2026-12-07 — Implementation progress: head-camera rendered behavior
- Added robot_camera with the calibrated native sensor, optical TF, Gazebo-to-ROS streams and isolated camera fixtures. Focused Gazebo qualification passed five cases. In one run the marker center rows were 240.0, 381.5 and 253.0 at the three measured poses, all within their independently projected bounds. Both ordinary GUI and headless launches delivered RGB/calibration pairs and responded to a head command.
- Evidence: specs/003-head-camera/verification.md, log/head_camera_validation/calibration-render.log and camera-focused.xml. Explicit SDF projection parameters fixed native float-derived P drift without widening the test bounds. Direct bridge invocation avoids the locally unavailable ros2 run verb. The world-path regression fixed selection of paths containing spaces and quotes while preserving installed symlink paths.
- The latest fast gate passed 153 reported results. One full run was cancelled for the world-path fix, and an overlapping fast attempt inherited its failing results. A fresh sequential full run and independent review are in progress. Hardware and combined driving are outside this feature.

### 2026-12-07 — Review remediation: camera capture epoch and hold cadence
- The independent reviewer confirmed the prior rendered images and native hold traces. Review found that the test could skip a simulation rewind between phases and pair a frame from the previous epoch with a new pose. The observer now keeps its native trace cursor across phases, clears queued observations on rewind and fails the affected run. Holds also require consecutive native iterations at the existing fixture's 1 ms cadence.
- Evidence: src/robot_camera/test/camera_observer.py, test_camera_interfaces.py and specs/003-head-camera/data-model.md. The new rewind cases failed before the fix and all 15 interface cases passed afterward. The final project gates and reviewer disposition are pending.

### 2026-12-07 — Completion: simulated head camera qualified
- Closed all 28 tasks for 003-head-camera. Installed launch publishes calibrated RGB8 images and the fixed optical frame on the actuated head. The final stationary marker run measured a 141.5 px downward shift on head-up, a neutral return within its pose-dependent interval, and zero marker pixels in a fresh out-of-view image.
- Evidence: specs/003-head-camera/verification.md, log/head_camera_validation/implementation/{fast,full}.log and full xUnit. Both gates returned zero (155 and 207 reported results with zero errors, failures or skips). All 37 independent camera cases passed, including five rendered tests. The reviewer accepted the rewind and cadence remediation with no open findings. Installed GUI/headless streams and the quickstart CLI probe passed.
- Limitations: simulation only. GUI pixels were measured via ROS; no visual inspection of the Gazebo window. No physical camera or simultaneous drive qualification. Changes are local on 002-moving-tracks.

### 2026-12-08 — Commit: head camera on its task branch
- The user requested a separate branch named for the task. Created 003-head-camera from the verified Moving Tracks base c20c7a8 for the camera implementation, specification, tests and documentation. Preserved the pre-existing local AGENTS.md edit separately.
- The pre-commit fast and full gates returned zero with 155 and 207 reported results and zero errors, failures or skips. Evidence is under log/head_camera_validation/precommit-2026-12-08/. The commit is local.

### 2026-12-09 — Specification: combined motion and camera test
- Created and selected [004-motion-camera-test](specs/004-motion-camera-test/spec.md). One simulated robot looks up and down, turns both ways, identifies four fixed landmarks over a measured full turn and approaches the starting landmark. Cardinal angles are observed crossings using the existing continuous drive commands.
- Verified active feature resolution, six scenarios, six requirements, three outcomes, four local links and 16 completed checklist items. No specification hooks configured.
- Planning is next. The combined Gazebo test has not been implemented or run.

### 2026-12-13 — Planning and task generation for combined motion and camera verification
- Spec Kit initially reported a missing plan on 004-motion-camera-test. Created the [plan](specs/004-motion-camera-test/plan.md), research, data model, observation contract and quickstart, then generated [33 unchecked tasks](specs/004-motion-camera-test/tasks.md). The design composes the existing model generators in a test fixture and pairs native image sequences with public images and measured poses to prove consecutive views at turns.
- Spec Kit found all artifacts. Validated six phases, 33 sequential IDs with paths and labels, 11 parallel opportunities, all 15 AC/FR/SC identifiers and 29 local links. No hooks configured.
- Implementation, project gates, Gazebo runs and independent review remain pending. Verify moving capture timing, native sequence behavior, rendered colors and coast bounds before qualifying the integrated run.

### 2026-12-13 — Analysis of combined motion and camera verification
- Reviewed [004 artifacts](specs/004-motion-camera-test/tasks.md). All nine FR/SC items have tasks among 33 unchecked steps. High findings cover missing camera liveness between checkpoints, transient drive expiry hidden by best-effort delivery, and the 60 s ament suite default competing with per-checkpoint deadlines. Also reconcile the clearance axis and verify stopped pitch views.
- Evidence: spec AC-06, contracts/observations.md lines 9–17, data-model.md lines 5–23, tasks T014/T017/T021/T027/T029, installed ament_add_test.cmake lines 75–76 and src/robot_camera/CMakeLists.txt line 21. Prerequisites passed. No feature artifacts changed or runtime tests performed. Remediation awaits user direction.

### 2026-12-13 — Approved corrections and repeat analysis for 004
- Resolved the five findings from the preceding analysis in the [specification](specs/004-motion-camera-test/spec.md), plan, research, data model, contract, quickstart and tasks. Added native capture period and sequence checks, acceptance counter and deadline tracking through STOP, per-checkpoint budgets with the existing rendered CTest timeout policy, world-X clearance through coast and measured rest at each pitch capture.
- Verified the drive acceptance-before-expiry order in src/robot_drive/src/drive_ros.cpp and the existing test_camera_gazebo TIMEOUT 0 via CTest JSON. Spec Kit prerequisites passed. Checked 35 links, 33 unchecked tasks, all 15 AC/FR/SC references and five correction mappings. Repeat review found no remaining blocking artifact issue.
- Documentation only. Combined runtime behavior, renderer cadence and physical rest remain to be verified during implementation. No project gate or Gazebo run performed.

### 2026-12-13 — Implementation progress for 004
- Completed the combined fixture and first two focused milestones. The rendered circuit identified A/B/C/D/A with both bracketing captures at all four turns. The first head-up case exposed repeating micron-scale movement every 190 physics steps despite zero drive torque. Approaching via the leading edge of the existing pitch band and then commanding the exact target before the hold produced four resting views at rows 240, 396, 84 and 240 without changing rest limits.
- Evidence: specs/004-motion-camera-test/verification.md, log/motion_camera_validation/{turn1,pitch1,pitch-preload}.log and 30 passing focused fast cases. The precise solver cause is unconfirmed. Approach, continuous qualification, gates and independent review remain pending.

### 2026-12-13 — Combined runs and reviewer corrections for 004
- Standalone approach and two fresh combined runs passed. Each combined run recorded 348 continuous native images, A/B/C/D/A, four settled pitch views and 44 to 61 px growth on about 0.267 m of travel. The reviewer found a missing direction/STOP check on renewals. Added checks against the publication queue plus failure diagnostics and deferred the pass verdict until teardown. Reviewer cleared the code changes. Replayed both histories with all 159 acceptances per run passing.
- Evidence: specs/004-motion-camera-test/verification.md, log/motion_camera_validation/qualification/{fast.log,fast-xunit/,cleanup-probe.log}. The fast gate passed 199 reported results including all 43 focused fast cases. An injected cleanup failure propagated and left no passing verdict. Full gate and final evidence review are in progress.

### 2026-12-13 — Completion of 004 in simulation
- Closed all 33 tasks for the [combined motion and camera test](specs/004-motion-camera-test/verification.md). The final fast and full gates exited zero with 199 and 256 reported results (188 and 239 individual cases), zero errors, failures or skips. All 43 new fast cases and four rendered tests passed. The independent reviewer cleared the fixes and final evidence.
- Evidence: log/motion_camera_validation/qualification/ and test_combined-c0880105903d4397a0c56214b9f556d3. The final run captured 349 consecutive frames, verified A/B/C/D/A, pitch rows 240/396/84/240, 158 accepted drive commands, 0.26684 m forward travel, height growth 44 to 60 px and 0.72709 m minimum clearance.
- Simulation only, sequential maneuvers. The fixture uses an intermediate public pitch command before the exact target to avoid measured chassis creep. The local generator prefix emitted a setup warning. Changes remain local on 004-motion-camera-test.

### 2026-12-13 — Publication of 004-motion-camera-test
- Pushed design 297a735 and implementation 3748bef to origin/004-motion-camera-test at the user's request. The branch now tracks that upstream. Git ls-remote confirmed the implementation commit.
- The pre-commit ./scripts/check.sh passed 199 reported results with zero errors, failures or skips (log/motion_camera_validation/precommit-fast.log). The full simulation results are recorded in [verification.md](specs/004-motion-camera-test/verification.md).
