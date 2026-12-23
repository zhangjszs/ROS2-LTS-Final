# AGENTS.md

Full project context (architecture, data flow, package roles) lives in **[CLAUDE.md](CLAUDE.md)** — read its "Local Validation Loop" notes for the rationale behind the gates. This file is the agent engineering contract. Continuity state from prior agent sessions lives in `.agent/` — read `.agent/HANDOFF.md` first if resuming; file map and history notes: [`.agent/README.md`](.agent/README.md).

## Collaboration & integration (长期契约，历史文件中的「协作契约」指本节)

Trunk development: `main` has no branch protection, so regular changes run the required gates locally (see Validate), get a self-review, then are **committed and pushed to `main` directly**. Each commit is a coherent, independently reviewable logical change — normally including its regression tests; don't split by file/line count or mix unrelated work. Push consolidated batches — every push, even docs-only, triggers a full ~14 min CI run (D-010); push early only for required remote validation, blockers or handoff, and record why. Never bypass validation to reduce CI runs; ROS safety and verification take precedence over noise reduction.

- **Git red lines (D-006)**: never `force push`, `reset --hard`, or `clean -fd`. Never merge, close issues, or rewrite shared branches beyond the authorization granted here.
- **PR / dedicated branches only for**: major architecture changes, safety-critical changes (control law, gate criteria, CI topology), breaking changes, complex migrations, parallel-work conflicts, or milestone work the Planner must review pre-merge (e.g. mounting a new gate, #92). Everything else lands on `main` directly. When a PR is warranted, make it one issue per PR, consolidate a review round's corrections into it, squash-merge under existing policy, and delete the merged temp branch (local + remote) immediately — preserving audit/rollback/release history where independently useful.
- **Issues track real work** (reproducible defects, user decisions, milestones), not every development action. Lifecycle labels: `in-progress` → `in-review` → closed by Planner; new findings found while executing go in as `auto-discovered` for Planner triage.
- **Roles (D-006)**: Planner owns queue governance, acceptance, issue closing, and the decision ledger (`.agent/DECISIONS.md`); Executor implements, transitions issue states, and files execution reports. Closing issues is Planner's call — Executor never closes on behalf. Low-risk task splitting/joining is Planner's own decision, no user round-trip.
- **Execution report = acceptance surface**: when working an issue, paste the full report into that issue — changes, verification evidence (real commands + exit codes + key output), remaining risks. It replaces PR review.
- **Issue comment discipline**: comment on claims, material decisions, blockers, delivery evidence (SHA, tests, remaining risks), and consolidated acceptance only — no redundant progress comments. Required project state, handoff, negative-test and safety evidence is always preserved, never trimmed for noise reduction.
- **`.agent/` state discipline** (details in `.agent/README.md`): code and state commits stay separate (D-006) but travel in the same push batch. Update state files only on a substantive trigger — status transition, context recovery, cross-agent handoff, an important decision, or delivery/acceptance evidence — never just to satisfy the daily loop; a round with no substance updates nothing and commits nothing. Empty-queue rounds don't re-run gates (evidence already in `build/drive_gates/{last.json,history.jsonl}`).
- **Verification honesty**: distinguish *verified locally / CI green / merged / actually running*; never fabricate results or present unverified work as done. Before concluding "the environment is broken", first rule out the query tool itself being dead — `rc=124` is a timeout, not an empty graph (#82).
- **Autonomy vs escalation**: work autonomously within the queue and this contract — don't ask item-by-item. Escalate to a human for irreversible actions, safety risk, or anything outside granted scope. Planner pending-decisions follow the 3-day default rule (DECISIONS.md §6.3).
- **Untouchable**: `research/*` draft branches and their PRs (user's own research; never merged to production `main`).

## Build

- `colcon build --symlink-install` picks up `colcon_defaults.yaml` (mold linker, ccache, `parallel-workers: 4`, `BUILD_TESTING=OFF`). Do NOT raise `parallel-workers` — 24 threads on 19 GB RAM swap-thrashes.
- A CLI `--cmake-args` list **replaces** the file's list, so repeat mold/ccache every time (see `ci.yml` build step for the exact list). Single package: `colcon build --packages-select <name>`.
- Always exclude the test-less packages: `--packages-ignore hello_world huat_launch` (demo / launch-only).
- `tests/` has `COLCON_IGNORE` — the plain-CMake core suite is never built by colcon (see Tests).

## Validate (mirrors CI — run this, don't improvise)

- One entry point: `bash scripts/drive_gates.sh` (~10 min). `QUICK=1` = lint + no-ROS core only (seconds, run after every edit batch). `SKIP_BUILD=1` = runtime gates on an existing build.
- Do NOT write ad-hoc verification when a `scripts/*.sh` gate already covers it — extend the script so the fix lands in CI too.
- `bash scripts/lint_cpp.sh`: fails if clang-format/cppcheck are missing (bypass only via `ALLOW_MISSING_TOOLS=1`, with a written reason). `bash scripts/lint_shell.sh`: `bash -n` is mandatory; shellcheck is advisory unless `--strict`.
- `colcon test --packages-ignore hello_world huat_launch && colcon test-result --verbose` — the `test-result` step is what actually fails the build on test failures.
- Right-size verification to the change: full gates for code, lint-only for scripts, link/consistency check for docs-only edits — but never weaken a gate the change could affect.

## Runtime env (local ≠ CI)

- Local ROS distro is **lyrical** (`/opt/ros/lyrical`); CI runs **Jazzy**. Source both workspaces for runtime gates: `source /opt/ros/<distro>/setup.bash && source install/setup.bash`.
- Multi-node gates need `export FASTDDS_BUILTIN_TRANSPORTS=SHM` locally (local UDP-multicast discovery is unreliable behind VPN; not needed on CI).
- `drive_gates.sh` already points `ROS_HOME`/`TMPDIR` into `build/` — don't override; a read-only `/tmp` prevents the ros2 daemon from starting.
- Agent non-login shells miss `~/.local/bin` (mold/ccache live there): `export PATH="$HOME/.local/bin:$PATH"` before build/verify. Empty `which` results are a false negative — don't reinstall or purge caches.
- Local clang-format 21 vs older CI version: trailing-comment alignment rules diverge → keep comments on their own lines.
- CI's "Prepare ROS 2 jazzy" step can hang (#72): after ~20 min stuck, `gh run cancel` + `gh run rerun`; do not "fix" code or CI for it.
- WSL2 sim is too slow for the 180 s budget over the 260 m skidpad: `skidpad_finish_smoke.sh`'s positive arm is red locally by default (`BUDGET_SEC=420` is green) — a known environment limit, not a regression.
- Don't run builds/tests in parallel with closed-loop runtime gates (they carry wall-clock criteria). Sim timestamps display as anomalously large epochs (1793xxx) — cosmetic only, criteria unaffected.

## ros2 queries: always via daemon

- Assertion queries (`ros2 node|topic|service list|info`) must use the ros2cli daemon. Never `--no-daemon` — it returns empty tables before DDS discovery converges (machine-checked by `lint_shell.sh`, past main-branch reds).
- Gate scripts start with `timeout 20 ros2 daemon stop` → **explicit `ros2 daemon start`** → `sleep 3`. Do NOT assume later calls rebuild the daemon automatically: in fresh per-session environments it dies with its parent and assertion queries hang with `rc=124` (#82; `drive_gates.sh` already does this).

## Tests: Core/ROS boundary (ADR: `docs/CORE_ROS_BOUNDARY_ADR.md`)

- New algorithm logic goes in **Core**: header-only, C++20 stdlib only — no `rclcpp`, no generated message headers. ROS stays in the adapter layer; `concept` duck-typing bridges them.
- Every `src/**/test/test_*.cpp` must be accounted for in `tests/core_standalone/CMakeLists.txt`: `add_core_test(...)` if it compiles without ROS, otherwise a reason in the exclusion list — else `core_standalone_check.sh` (ASan+UBSan, no ROS/DDS) fails.
- Contract topics (`vehicle_state`, `pathlimits`, `vehicle_command`, `stop`, `/system/state`): build QoS only via `common_msgs::contract::makeQoS(spec)` (`src/common/common_msgs/include/common_msgs/interface_contract_qos.hpp`, spec in `interface_contract.h`). Publishing to a latched topic with default (volatile) QoS silently delivers nothing. Topic/QoS changes must update `docs/INTERFACE_CONTRACT.md` + `scripts/qos_contract_check.sh` together.

## CMake / C++20

- Target-based only: `common_msgs::common_msgs`, `rclcpp::rclcpp`. Forbidden: `${rclcpp_LIBRARIES}`, `${pkg}_INCLUDE_DIRS`, recompiling business `.cpp` sources inside tests (link the lib).
- `.clang-format`: Google base, 4-space, 120 cols. When touching code, prefer `<numbers>`, designated initializers, `std::format`/`span`/`ranges`, `<=>`, `std::jthread` over legacy equivalents.
- Fast format gate for staged files: `cp scripts/git-hooks/pre-commit .git/hooks/ && chmod +x .git/hooks/pre-commit`.
- Optional-to-install local pre-push candidate (#126): follow [local gate installation and rollback](docs/LOCAL_PUSH_GATES.md). It runs full `drive_gates.sh` and current #107 lease GREEN without changing source. CI topology remains unchanged: isolated Jazzy #107 RED→GREEN and exact-SHA cloud evidence remain required for safety and pushes that do not execute the hook. Do not remove cloud hard gates on the strength of the local hook alone.

## Tuning (frozen protocol)

- Only entry: `bash scripts/tuning_driver.sh` (precheck: `python3 scripts/tuning_precheck.py selftest`); declaration: `config/mpc_tuning_declaration.json`. Never loosen criteria after seeing results — new rounds need a re-declared round + pre-registration (`docs/MPC_TUNING_FREEZE.md`).

## Issues

- Tracker: `zhangjszs/ROS2-LTS-Final` via `gh`. Agent-ready label is `ready-for-agent`; human work is `ready-for-human` (map in `docs/agents/triage-labels.md`). Long-term decisions live in `.agent/DECISIONS.md` — treat adopted entries as standing constraints; don't re-ask settled questions unless new facts invalidate them.
