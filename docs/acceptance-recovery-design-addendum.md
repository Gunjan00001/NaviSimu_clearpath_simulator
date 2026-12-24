# Acceptance Recovery — Design and Planning Document Addendum

**Date:** 2026-12-24
**Use with:** `docs/plan-acceptance-recovery.md`.
**Status:** Applied to the repository docs on 2026-12-24 (see the changes below for rationale and exact wording).
**Why:** Attempt 20 (TEST-0065) left two hard gates failing: coverage 64.18/82.45/81.88% (need ≥95%) and ATE 0.620/0.783/0.395 m (need ≤0.25 m). The design documents had described 12 m radial dead zones and `INF`-beam exclusions introduced during earlier fixes; those rules were superseded before the GPU runtime agent changes code.

The applied changes (paths relative to the repo root) are recorded below:

## 1. `docs/design.md`

### 1.1 Replace the radial dead-zone rule in §5.6 (Failure blacklist and retries)

Replace the long "Unproductive success" / dead-zone paragraph with this rule:

> - **Cluster-only retirement after zero-progress or invalid viewpoints.** When a settled goal adds less known interior map area than `max(0.25 m², 0.02 × predicted_gain_m2)`, or when an active goal's viewpoint becomes invalid before completion, retire the specific free frontier cells of that goal's `FrontierCluster` via the `ignored_frontier` mask passed to `choose_goal`, and blacklist that viewpoint's 1 m cell. Add **no radial dead zone** around it. Neighboring frontiers and valid interior viewpoints remain eligible; an unproductive frontier is attempted once and is then ignored.
> - **Exterior boundary is the warehouse envelope only.** Cells outside the known warehouse envelope (§2; §4; §5.1) are clipped to blocked in the published `/map` and planning grid. `INF`/no-return LiDAR beams through an open doorway are not an exploration target because exterior cells are not unknown interior space. `nonfinite_beam_fraction` may be logged for diagnostics, but it must not create a no-frontier exclusion zone or cancel valid viewpoints.
> - Blacklist entries and retired frontier cells are written to the run summary.

Remove the older text that instructs adding a 12 m `dead_zones` entry or the `open_boundary_beam_fraction: 0.35` zone/cancellation rule. The full history remains in `failure.md` TEST-0057 through TEST-0065 and `CHANGELOG.md`; do not erase the history, only update the current rule.

### 1.2 Add a coverage-radius definition to §7 (Outputs and evaluation)

Add:

> **Coverage reachable mask radius.** Coverage uses the robot's physical horizontal footprint: the circumscribed radius about `base_link` measured from the generated robot collision geometry (chassis, camera, LiDAR, fenders). It is not the planner's safety clearance or Nav2 inflation radius. Record the measured footprint radius and its source in this design and in `navsimu_eval/reference/README.md`; `scripts/run_acceptance.py` defaults to the same value. Referencing this radius must not be used to choose a convenient pass value.

Keep the other gates unchanged (coverage ≥95%, ATE RMSE ≤0.25 m, 0 collisions, maps saved, three seeds).

### 1.3 Add a long-run localization validation rule to §5/§7

Add:

> **Long-run localization validation.** Before acceptance on changed cuVSLAM settings, replay one recorded representative sensor bag through the real cuVSLAM adapter for each candidate setting. Compare against a separate evaluation-only ground-truth trajectory: ATE RMSE, per-time error, tracking-loss intervals, and map-jump count/speed. Change one supported setting at a time; choose a setting only if it lowers ATE and map jumps without increasing lost tracking. Offline replay is diagnostics/evaluation only; the robot runtime uses live sensors. If no supported cuVSLAM setting meets the ATE gate, that is a design escalation—not permission to relax the gate or add a second SLAM system.

### 1.4 Keep these existing rules unchanged

- Known warehouse envelope `x ∈ [-15.1, 15.1]`, `y ∈ [-25.0, 25.2]` m is the only prior geometry given to the robot; no interior layout or reference map.
- `occupancy_mapper` clips published `/map` outside the envelope; mission clamps the planning grid and excludes clipped cells from known-area progress accounting.
- cuVSLAM remains the only localization authority; RGB-D-only production mode stays unless separately fixed and validated.
- Robot-stack isolation from ground truth and reference map.

## 2. `docs/plan.md`

Append a section:

```markdown
## Post-attempt-20 Recovery Addendum (2026-12-24)

Attempt 20/TEST-0065 passed FINISHED, zero collisions, maps saved, and map/replay outputs,
but failed coverage (64.18/82.45/81.88% vs ≥95%) and ATE (0.620/0.783/0.395 m vs ≤0.25 m).

The current follow-up work is `docs/plan-acceptance-recovery.md`. It supersedes the
12 m radial dead-zone portions of Tasks 3–6 above and adds:
- Workstream A: cluster-only retirement, coverage-difference diagnosis, footprint-radius audit;
- Workstream B: sequential acceptance runs, recorded-bag cuVSLAM replay A/B, and final sequential acceptance.

Do not start the release tag until all three seeds pass every gate under that recovery plan.
```

## 3. `rules.md`

Under "Fixed architecture rules" add:

- **Known envelope, no radial dead zones.** The outer warehouse rectangle (`x ∈ [-15.1,15.1]`, `y ∈ [-25,25.2]` m) is the only exterior boundary prior; exterior cells are clipped to blocked in `/map` and planning. Do not use a radial dead zone to exclude valid interior viewpoints; retire only the specific frontier cells of an unproductive or invalid goal (plus the 1 m viewpoint blacklist).
- **Evaluator radius is physical.** The coverage reachable mask uses the robot's measured physical footprint radius, not planning inflation or a chosen value to pass.

Under "Runtime and testing" add:

- Long-run localization settings changes require an offline replay comparison (same recorded bag, one setting at a time, ATE and map-jump reporting) before live acceptance.
- Acceptance seeds run sequentially or on dedicated non-shared resources; never run the three acceptance seeds concurrently.

## 4. `README.md` and `CHANGELOG.md` (at closeout, not before code)

- At the end of each diagnostic milestone, update `README.md` status with the actual attempt number, per-seed gate results, and whether `v0.1.0` was tagged. Do not repeat "final run" until the gates pass or the user stops the work.
- `CHANGELOG.md` gets one concise entry for dead-zone removal, radius audit, and any chosen cuVSLAM setting, with test IDs from `failure.md`.
- The authoritative test results stay in `failure.md`; `docs/acceptance/attemptXX/` holds the archived maps and reports.

## 5. What must not be changed in this recovery

- Gate thresholds or seed count.
- The envelope values or moving reference data into the robot stack.
- The single-localizer architecture; do not add a second SLAM.
- Existing append-only `failure.md` entries; append new test IDs (next acceptance ID after TEST-0065 is TEST-0066; keep TEST-0090).
