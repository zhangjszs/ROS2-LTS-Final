#!/usr/bin/env bash
# ==============================================================================
# 一条命令跑完整门禁（本地与 CI 同一套判据），供人、cron、agent 复用。
#
#   bash scripts/drive_gates.sh              # 全跑（含构建，慢）
#   SKIP_BUILD=1 bash scripts/drive_gates.sh # 只跑运行时门禁（已构建过时用）
#   QUICK=1     bash scripts/drive_gates.sh # lint + 无 ROS 独立检查（秒级，改完就跑）
#
# 退出码只反映**硬门禁**；三条容差型集成门禁（闭环 / 闭环故障样本 / 故障注入）观察期已攒够
# 连续绿（CI 步骤记录 + 本脚本 history.jsonl，台账见 #17），已随 ci.yml 转正为硬门禁。
# 结果同时写成 build/drive_gates/last.json + 追加 build/drive_gates/history.{log,jsonl}，
# 让任何定时机制（GitHub Actions cron / CI / agent）都读同一份证据而不是各自重述。
# ==============================================================================
set -uo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"
cd "${ROOT}" || exit 1

OUT=build/drive_gates
mkdir -p "${OUT}"
: "${ROS_HOME:=${ROOT}/build/.ros}"
export ROS_HOME
mkdir -p "${ROS_HOME}"
# ros2cli daemon 的 socket 落在 tempfile.gettempdir()（默认 /tmp）。只读 /tmp 的环境里
# daemon 根本起不来，`ros2 node list` 会返回空表、把全部节点误判为"未注册"。
# 指到工作区内可写目录，而不是让各门禁脚本去绕 daemon。
: "${TMPDIR:=${ROOT}/build/tmp}"
export TMPDIR
mkdir -p "${TMPDIR}"

# 运行时门禁靠 ros2cli daemon 持续维护的图（`ros2 topic info --no-daemon` 会从零发现、
# 端点未收敛就返回 0 —— 已在 Jazzy CI 实测导致误报，故不得改走 --no-daemon）。
# 残留/空转的 daemon 会让 `ros2 node list` 返回空表、把全部节点误判为未注册；
# 这里先停一次，再**显式启动**：只 stop 而指望后续调用自动重建，在“每次执行都新建
# 进程/会话”的环境（容器 / agent 沙箱）里不可靠——daemon 随父进程退出，`ros2 node list`
# 会一直超时返回空表。#82 本机实测差异：仅 stop → 查询 rc=124(超时)、空表；显式 start + sleep
# → 同会话内 node list 正常上图且 topic echo 能吃到 HuatCarstate。CI 上无旧 daemon，
# start 等同于后续调用自动创建，无副作用。
timeout 20 ros2 daemon stop >/dev/null 2>&1 || true
timeout 40 ros2 daemon start >/dev/null 2>&1 || true
sleep 3

started_at="$(date -u +%Y-%m-%dT%H:%M:%SZ)"
t0=$(date +%s)
if [ -z "${FASTDDS_BUILTIN_TRANSPORTS:-}" ]; then
    echo "note: FASTDDS_BUILTIN_TRANSPORTS 未设置；本机若 UDP 组播被 VPN 挡住，"
    echo "      运行时门禁可能因 DDS 发现失败而红（CI 上无需设置）。"
fi

# ROS 环境：调用方已 source 就沿用，否则尽力自行 source。
# 关键：colcon/ROS 生成的 setup.sh 引用未定义变量，在 `set -u` 下直接终止本脚本
# （实测：source install/setup.bash 后立刻 rc=1 且零输出）。所以 source 必须临时关 nounset。
source_sh() {
    local f="$1"
    [ -f "${f}" ] || return 0
    set +u
    # shellcheck disable=SC1090
    source "${f}" 2>/dev/null || true
    set -u
}

if ! command -v ros2 >/dev/null 2>&1; then
    for cand in /opt/ros/*/setup.bash; do
        [ -f "${cand}" ] && { source_sh "${cand}"; break; }
    done
fi
if [ "${SKIP_SOURCE_WS:-0}" != 1 ]; then
    source_sh install/setup.bash
fi

# 全新 checkout 上构建前 install/ 还不存在，上面那次 source 会静默跳过；
# 因此构建完成后必须再 source 一次，否则后续 `ros2 run <pkg>` 全部报"Package not found"。
source_workspace() { source_sh install/setup.bash; }

HARD_FAIL=0
declare -a ROWS=()

# 与 CI 完全同一入口：hello_world（ament_python demo）与 huat_launch（纯 launch）无 C++ 测试。
IGNORE_PKGS="${IGNORE_PKGS:-hello_world huat_launch}"

# run_gate <name> <hard:1|0> <cmd...>
run_gate() {
    local name="$1" hard="$2"
    shift 2
    local log="${OUT}/${name}.log" t_start t_end rc status line
    t_start=$(date +%s)
    printf '%-26s' "$name"
    "$@" >"${log}" 2>&1
    rc=$?
    t_end=$(date +%s)
    if [ "${rc}" -eq 0 ]; then
        status="PASS"
    elif [ "${hard}" -eq 1 ]; then
        status="FAIL"
        HARD_FAIL=1
    else
        status="OBSERVE"
    fi
    line=$(( t_end - t_start ))
    echo "${status} (${line}s)"
    [ "${rc}" -ne 0 ] && tail -n 5 "${log}" | sed 's/^/    | /'
    ROWS+=("${name}|${hard}|${status}|${line}|${rc}")
    return 0
}

if [ "${QUICK:-0}" != 1 ]; then
    if [ "${SKIP_BUILD:-0}" != 1 ]; then
        # 注意：CLI 的 --cmake-args 会整体替换 colcon_defaults.yaml 的同名列表，
        # 因此 mold/ccache 必须重列（与 .github/workflows/ci.yml 逐项一致）。
        run_gate build 1 colcon build --symlink-install --packages-ignore ${IGNORE_PKGS} --cmake-args \
            -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20 -DCMAKE_LINKER_TYPE=MOLD \
            -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DBUILD_TESTING=ON
        run_gate test-run 1 colcon test --packages-ignore ${IGNORE_PKGS}
        run_gate test-enforce 1 colcon test-result --verbose
        source_workspace
    fi
fi

# lint 门同时盖 C++ 与 shell 两类静态检查（#41）；门名与判据位不变，
# 以免 drive_gates 的门清单与历史台账对不上。
run_gate lint 1 bash -c 'bash scripts/lint_cpp.sh && bash scripts/lint_shell.sh'
run_gate cpp20 1 bash scripts/check_cpp20.sh
run_gate core-standalone 1 bash scripts/core_standalone_check.sh
run_gate vehicle-state-replay-diff 1 python3 -m unittest discover -s tests -p 'test_vehicle_state_replay_*.py'
run_gate benchmark 1 bash scripts/benchmark_regression.sh
# #48：调参声明机检——预检单测 + 文档/声明一致性 + 参考配置可满足性（实跑两场参考）。
# 声明与准则只在调参轮使用，但它把“准则焊死/随手放宽”两类作弊在开跑前就卡住。
run_gate tuning-precheck 1 bash -c 'python3 scripts/tuning_precheck.py selftest && python3 scripts/tuning_precheck.py check-doc && python3 scripts/tuning_precheck.py check'
if [ "${QUICK:-0}" != 1 ]; then
    run_gate headless-smoke 1 bash scripts/headless_smoke.sh
    # #107：当前实现 GREEN 硬门；历史 RED→GREEN 需隔离 Jazzy workspace，不在本机替换源码。
    run_gate vehicle-state-lease 1 bash scripts/vehicle_state_lease_smoke.sh build/vehicle_state_lease
    run_gate qos-contract 1 bash scripts/qos_contract_check.sh
    run_gate closed-loop 1 bash scripts/closed_loop_sim_smoke.sh
    run_gate closed-loop-fault 1 bash scripts/closed_loop_fault_smoke.sh
    run_gate fault-injection 1 bash scripts/fault_injection_smoke.sh
    # #50：MPC 持续拒解出口冒烟（两臂：注入必点亮+安全侧保持；默认参数必不点亮）。
    run_gate mpc-reject-smoke 1 bash -c 'bash scripts/mpc_reject_smoke.sh build/mpc_reject reject && bash scripts/mpc_reject_smoke.sh build/mpc_reject normal'
    # #82：直线加速 **ROS 闭环**完赛（仲裁器链，两臂）：正样本需越线 + finish 恰好一次 +
    # REQUEST 锁存停 + 停进缓冲区；ENABLE_FINISH_EVENT=0 时**必须非 0 退出**——这一臂把
    # “靠看门狗/后门停车也能过”从门禁里排除掉，没有它整场门禁只是自证。
    run_gate accel-finish 1 bash -c 'bash scripts/acceleration_finish_smoke.sh build/accel_finish positive && ! ENABLE_FINISH_EVENT=0 bash scripts/acceleration_finish_smoke.sh build/accel_finish negative'
    # #91：八字绕环 **ROS 闭环**完赛（同一仲裁器链，两臂）：正样本需 #90 判据核 finish
    # 恰好一次（绕满双圆经出场通道）+ REQUEST 锁存停 + 横向走廊 ≤1.0m + 末速 <0.1；
    # REQUIRED_LAPS=3 时**必须非 0 退出**——车按赛程只绕 2 圈而判据按 3 圈计数永不满足，
    # 这证明计圈真的在工作（不是“到点就 finish”）；负样本选圈数臂而非事件禁用臂，
    # 与 accel 门禁的证伪维度互补。
    run_gate skidpad-finish 1 bash -c 'bash scripts/skidpad_finish_smoke.sh build/skidpad_finish positive && ! REQUIRED_LAPS=3 bash scripts/skidpad_finish_smoke.sh build/skidpad_finish negative'
    # #92：真值完赛 (#91) 不变；另用在线感知→规划链检查带符号绕角与断链。
    run_gate skidpad-closed-loop 1 bash scripts/skidpad_closed_loop_gate.sh build/skidpad_closed_loop
fi

elapsed=$(( $(date +%s) - t0 ))

# 机读结果（#17/#16 的观察窗口靠这份文件累计证据，而不是靠对话记忆）
{
    printf '{\n  "schema": "fsac.drive_gates/v1",\n  "started_at": "%s",\n  "elapsed_s": %d,\n  "hard_fail": %d,\n  "gates": [\n' \
        "${started_at}" "${elapsed}" "${HARD_FAIL}"
    for i in "${!ROWS[@]}"; do
        IFS='|' read -r name hard status secs rc <<<"${ROWS[$i]}"
        printf '    {"name": "%s", "hard": %s, "status": "%s", "seconds": %s, "rc": %s}%s\n' \
            "${name}" "${hard}" "${status}" "${secs}" "${rc}" "$([ "$i" -lt $((${#ROWS[@]} - 1)) ] && echo , || true)"
    done
    printf '  ]\n}\n'
} >"${OUT}/last.json"

{
    echo "${started_at}"
    for r in "${ROWS[@]}"; do echo "  $r"; done
    echo "  elapsed=${elapsed}s hard_fail=${HARD_FAIL}"
} >>"${OUT}/history.log"

# 机读历史（一行一次运行）：供“观察期何时可转硬门禁”直接数连续绿。
{
    printf '{"started_at":"%s","elapsed_s":%d,"hard_fail":%d,"gates":{' \
        "${started_at}" "${elapsed}" "${HARD_FAIL}"
    first=1
    for r in "${ROWS[@]}"; do
        IFS='|' read -r name hard status secs rc <<<"$r"
        [ "$first" -eq 1 ] && first=0 || printf ','
        printf '"%s":"%s"' "${name}" "${status}"
    done
    # Additive field: keep the legacy gates map (name -> status) unchanged.
    printf '},"gate_seconds":{'
    first=1
    for r in "${ROWS[@]}"; do
        IFS='|' read -r name hard status secs rc <<<"$r"
        [ "$first" -eq 1 ] && first=0 || printf ','
        printf '"%s":%s' "${name}" "${secs}"
    done
    printf '}}\n'
} >>"${OUT}/history.jsonl"

# Timing diagnostics are advisory, including when Python is unavailable.
python3 scripts/gate_budget_check.py || echo "WARN timing budget unavailable"

if [ "${HARD_FAIL}" -eq 0 ]; then
    echo "drive_gates: 全部硬门禁通过（${elapsed}s）；逐门结果见 ${OUT}/last.json"
else
    echo "drive_gates: 有硬门禁失败（${elapsed}s）——见 ${OUT}/*.log"
fi
exit "${HARD_FAIL}"
