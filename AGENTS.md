# AGENTS.md

Architecture and domain context live in **[CLAUDE.md](CLAUDE.md)**; cross-session continuity lives in `.agent/` (start with `.agent/HANDOFF.md`; file map: [`.agent/README.md`](.agent/README.md)).

## Collaboration & Integration

Trunk development on `main`: run required local gates, self-review, then commit and push directly in consolidated batches (every push triggers ~14 min CI, D-010; push early only for remote validation, blockers, or handoff, and state why). Keep each commit one logical change with its regression tests. Never bypass validation.

- **Git red lines (D-006)**: never `force push`, `reset --hard`, or `clean -fd`; never touch `research/*` draft branches/PRs.
- **PR / dedicated branch required only for**: major architecture changes, safety-critical changes (control law, gate criteria, CI topology), breaking changes, complex migrations, parallel-work conflicts, or milestone pre-merge review (e.g. #92). One issue per PR; squash-merge and delete temp branch (local + remote).
- **Roles (D-006)**: Planner owns queue governance, acceptance, issue closing, and `.agent/DECISIONS.md`; Executor implements, moves labels `in-progress` → `in-review`, and posts the full execution report (changes, real commands + exit codes + key output, remaining risks) in the issue. Executor never closes issues. New findings during execution are filed as `auto-discovered`.
- **Issue discipline**: track real work only (reproducible defects, user decisions, milestones). Comment only on claims, material decisions, blockers, delivery evidence, and consolidated acceptance — preserve all safety/negative-test evidence.
- **`.agent/` state**: separate code and state commits (D-006) in the same push batch. Update `.agent/` only on the 5 substantive triggers in `.agent/README.md`; empty-queue rounds do not write files, commit, or re-run gates (evidence lives in `build/drive_gates/{last.json,history.jsonl}`).
- **Honesty & autonomy**: distinguish *verified locally / CI green / merged / running*; never fabricate results. Rule out dead query tools before blaming the environment (`rc=124` = timeout, not empty graph, #82). Work autonomously within scope; escalate irreversible actions, safety risks, or out-of-scope decisions. Pending Planner decisions follow the 3-day default rule (DECISIONS.md §6.3).

## Build & Validate

- **Build**: `colcon build --symlink-install` uses `colcon_defaults.yaml` (`mold`, `ccache`, `parallel-workers: 4`, `BUILD_TESTING=OFF`). Never raise `parallel-workers` (24 threads on 19 GB RAM swap-thrashes). CLI `--cmake-args` **replaces** the defaults list — repeat mold/ccache flags (see `.github/workflows/ci.yml`). Always pass `--packages-ignore hello_world huat_launch`.
- **Tests**: `colcon test --packages-ignore hello_world huat_launch && colcon test-result --verbose` (`test-result` enforces failure exit code). `tests/` has `COLCON_IGNORE` for plain-CMake standalone core tests.
- **Gates (mirrors CI — extend scripts, don't improvise ad-hoc checks)**:
  - Fast static check (seconds): `bash scripts/lint_cpp.sh && bash scripts/lint_shell.sh` (includes CMake target-based/C++20, docs links, `docs/README.md` index, ROS 1 command guard, and `--no-daemon` guard). `lint_cpp.sh` fails if tools are missing (`ALLOW_MISSING_TOOLS=1` requires a written reason).
  - No-ROS core ASan+UBSan: `bash scripts/core_standalone_check.sh`.
  - Full local gate suite (~10 min): `bash scripts/drive_gates.sh`. `SKIP_BUILD=1` skips initial build/colcon-test; `QUICK=1` also skips multi-node ROS smokes (still runs `lint`, `cpp20` build, `core-standalone`, `benchmark`, `tuning-precheck`).
  - Pre-commit hook: `cp scripts/git-hooks/pre-commit .git/hooks/ && chmod +x .git/hooks/pre-commit`.
- Right-size verification to the change (full gates for code, lint for scripts, link/consistency check for docs) without weakening any affected gate.

## Runtime Environment (Local ≠ CI)

- Local ROS is **lyrical** (`/opt/ros/lyrical`); CI is **Jazzy**. Source `/opt/ros/<distro>/setup.bash` and `install/setup.bash` for runtime gates.
- Multi-node gates need `export FASTDDS_BUILTIN_TRANSPORTS=SHM` locally (UDP multicast breaks behind VPN; not needed on CI).
- Agent non-login shells miss `~/.local/bin` (`mold`/`ccache`): `export PATH="$HOME/.local/bin:$PATH"` before build/verify (empty `which` is a false negative — do not reinstall or purge caches).
- `drive_gates.sh` sets `ROS_HOME`/`TMPDIR` under `build/` (read-only `/tmp` breaks `ros2` daemon) — do not override.
- **ros2 daemon contract**: assertion queries (`ros2 node|topic|service list|info`) must use the daemon (never `--no-daemon`, machine-checked by `lint_shell.sh`). Gate scripts must run `timeout 20 ros2 daemon stop` → explicit `ros2 daemon start` → `sleep 3` (#82).
- **Known env quirks**: local `clang-format` 21 diverges from CI on trailing comments → keep comments on their own lines; CI "Prepare ROS 2 jazzy" hangs (#72) → cancel + rerun after ~20 min; WSL2 sim exceeds 180 s default budget on `skidpad_finish_smoke.sh` (`BUDGET_SEC=420` passes); never run builds/tests in parallel with wall-clock closed-loop gates; large sim epoch timestamps (`1793xxx`) are cosmetic.

## Architecture & Domain Contracts

- **Core/ROS boundary** (`docs/CORE_ROS_BOUNDARY_ADR.md`): new algorithm logic goes in header-only C++20 stdlib **Core** (no `rclcpp`, no generated msg headers); bridge ROS adapters via `concept` duck-typing. Every `src/**/test/test_*.cpp` must be registered (`add_core_test`) or explained in `tests/core_standalone/CMakeLists.txt` (enforced by `core_standalone_check.sh`).
- **Interface contract** (`docs/INTERFACE_CONTRACT.md`): build QoS for `vehicle_state`, `pathlimits`, `vehicle_command`, `stop`, `/system/state` exclusively via `common_msgs::contract::makeQoS(spec)` (`common_msgs/interface_contract_qos.hpp`). Default volatile QoS silently drops messages to latched topics. Topic/QoS changes must update `docs/INTERFACE_CONTRACT.md` + `scripts/qos_contract_check.sh` together.
- **CMake & C++20**: modern target-based CMake only (enforced by `lint_docs_and_cmake.sh`); `.clang-format` (Google, 4-space, 120 cols); prefer C++20 `<numbers>`, designated initializers, `std::format`/`span`/`ranges`, `<=>`, `std::jthread`.
- **MPC tuning (frozen)** (`docs/MPC_TUNING_FREEZE.md`): single entry `bash scripts/tuning_driver.sh` (precheck: `python3 scripts/tuning_precheck.py selftest`), declaration `config/mpc_tuning_declaration.json`. Never loosen criteria post-hoc.
- **Issues**: `zhangjszs/ROS2-LTS-Final` via `gh` (`ready-for-agent` / `ready-for-human`, see `docs/agents/triage-labels.md`). Adopted entries in `.agent/DECISIONS.md` are standing constraints.
