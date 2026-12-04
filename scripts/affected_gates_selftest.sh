#!/usr/bin/env bash
# #67: 不需要 ROS 的选包、失败传播回归；不进入 CI 门禁。
set -euo pipefail
script_dir=$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT
mkdir -p "$tmp/repo/scripts" "$tmp/repo/src/control/pure_pursuit" "$tmp/repo/src/planning/skidpad_planner" "$tmp/bin"
cp "$script_dir/affected_gates.sh" "$tmp/repo/scripts/"
cd "$tmp/repo"
git init -q
git -c user.name=fixture -c user.email=fixture@example.invalid commit --allow-empty -qm init
printf 'initial\n' > src/control/pure_pursuit/code.cpp
printf 'initial\n' > src/planning/skidpad_planner/code.cpp
git add src scripts
git -c user.name=fixture -c user.email=fixture@example.invalid commit -qm baseline
git update-ref refs/remotes/origin/main HEAD
export CALLS="$tmp/calls"
cat > "$tmp/bin/colcon" <<'STUB'
#!/usr/bin/env bash
set -eu
printf '%s\n' "$*" >> "$CALLS"
if [[ "$1" == list ]]; then
    printf 'pure_pursuit\tsrc/control/pure_pursuit\t(ros.ament_cmake)\nskidpad_planner\tsrc/planning/skidpad_planner\t(ros.ament_cmake)\n'
fi
if [[ "$1" == test-result && "${FAIL_RESULT:-0}" == 1 ]]; then exit 7; fi
STUB
chmod +x "$tmp/bin/colcon"
export PATH="$tmp/bin:$PATH"

# 无源码变更不调用 colcon。
: > "$CALLS"
bash scripts/affected_gates.sh
[[ ! -s "$CALLS" ]]
# 隐藏索引标记会让 Git diff 漏掉真实修改，必须明确拒绝增量判断。
for flag in assume-unchanged skip-worktree; do
    git update-index "--$flag" src/control/pure_pursuit/code.cpp
    printf 'hidden\n' > src/control/pure_pursuit/code.cpp
    : > "$CALLS"
    if bash scripts/affected_gates.sh; then
        echo "hidden source change ($flag) was silently ignored" >&2; exit 1
    else
        [[ $? == 2 ]]
    fi
    [[ ! -s "$CALLS" ]]
    git update-index "--no-$flag" src/control/pure_pursuit/code.cpp
    printf 'initial\n' > src/control/pure_pursuit/code.cpp
done
# 嵌套路径必须选择包名而非 control；build/test 使用相同反向依赖选择。
printf 'change\n' >> src/control/pure_pursuit/code.cpp
bash scripts/affected_gates.sh
grep -q '^build .*--packages-above pure_pursuit --packages-ignore' "$CALLS"
grep -q '^test --packages-above pure_pursuit --packages-ignore' "$CALLS"
grep -q '^test-result --verbose$' "$CALLS"
# 暂存、未跟踪与分支提交覆盖。
git add src/control/pure_pursuit/code.cpp
git -c user.name=fixture -c user.email=fixture@example.invalid commit -qm change
printf 'new\n' > src/planning/skidpad_planner/new.cpp
: > "$CALLS"
bash scripts/affected_gates.sh
grep -q '^test --packages-above pure_pursuit skidpad_planner --packages-ignore' "$CALLS"
# test-result 失败必须传播。
if FAIL_RESULT=1 bash scripts/affected_gates.sh; then
    echo 'test-result failure was swallowed' >&2; exit 1
else
    [[ $? == 7 ]]
fi
# 无法归属的源码/共享配置不得静默成功。
printf 'shared\n' > src/shared.txt
: > "$CALLS"
if bash scripts/affected_gates.sh; then
    echo 'unknown source was silently ignored' >&2; exit 1
else
    [[ $? == 2 ]]
fi
! grep -q '^build ' "$CALLS"
# 无效 base 也不能伪造无变更。
if bash scripts/affected_gates.sh does-not-exist; then
    echo 'invalid base was silently ignored' >&2; exit 1
fi
echo 'affected_gates selftest passed (synthetic git/colcon fixture only)'
