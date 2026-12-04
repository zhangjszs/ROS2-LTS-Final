#!/usr/bin/env bash
# 本地增量反馈（#67），不能替代 drive_gates.sh / CI 全量门禁。
set -euo pipefail

root=$(git -C "$(dirname "${BASH_SOURCE[0]}")" rev-parse --show-toplevel)
cd "$root"
base=${1:-origin/main}
if [[ $# -gt 1 ]]; then
    echo '用法: bash scripts/affected_gates.sh [base-ref]' >&2
    exit 2
fi
anchor=$(git merge-base "$base" HEAD)
tmp=$(mktemp -d)
trap 'rm -rf "$tmp"' EXIT

# Git 索引标记可隐藏实际源码修改；此时不能可靠计算增量包集合。
git ls-files -v -z -- src > "$tmp/index"
while IFS= read -r -d '' entry; do
    case "$entry" in
        [a-zS]\ *)
            echo "源码索引存在 assume-unchanged 或 skip-worktree: ${entry:2}; 请解除标记后重试" >&2
            exit 2 ;;
    esac
done < "$tmp/index"

# 保留 NUL 分隔，包含分支提交、暂存、工作区和未跟踪源码。
# 不把 git 失败误判成空变更；重命名按删除+新增处理。
git diff --no-renames --name-only -z "$anchor" HEAD -- src > "$tmp/changed"
git diff --cached --no-renames --name-only -z -- src >> "$tmp/changed"
git diff --no-renames --name-only -z -- src >> "$tmp/changed"
git ls-files --others --exclude-standard -z -- src >> "$tmp/changed"
if [[ ! -s "$tmp/changed" ]]; then
    echo 'no src changes (仅增量门禁；不代表全量验证通过)'
    exit 0
fi

colcon list --base-paths src > "$tmp/packages"
declare -a names=() paths=() selected=()
while IFS=$'\t' read -r name path _; do
    [[ -n "$name" && -n "$path" ]] || continue
    path=${path#./}
    path=${path%/}
    [[ "$path" == src/* && "$name" =~ ^[a-zA-Z0-9_]+$ ]] || {
        echo "无法确认 ROS 包: $name ($path); 请运行全量门禁" >&2
        exit 2
    }
    names+=("$name")
    paths+=("$path")
done < "$tmp/packages"
while IFS= read -r -d '' changed; do
    found=-1
    for i in "${!paths[@]}"; do
        if [[ "$changed" == "${paths[i]}/"* ]]; then
            if (( found == -1 || ${#paths[i]} > ${#paths[found]} )); then
                found=$i
            fi
        fi
    done
    if (( found == -1 )); then
        echo "源码变更无法归属现有包: $changed; 请运行全量门禁" >&2
        exit 2
    fi
    name=${names[found]}
    case "$name" in
        hello_world|huat_launch)
            echo "变更涉及排除包 $name; 请运行全量门禁" >&2
            exit 2 ;;
    esac
    selected+=("$name")
done < "$tmp/changed"
mapfile -t selected < <(printf '%s\n' "${selected[@]}" | sort -u)
printf '直接受影响的包: %s\n' "${selected[*]}"
# --packages-above 包括所选包及反向依赖；两步使用相同选择。
# 已构建的上游依赖是本地增量模式的前置条件。
colcon build --symlink-install --packages-above "${selected[@]}" \
    --packages-ignore hello_world huat_launch \
    --cmake-args -DCMAKE_BUILD_TYPE=Release -DCMAKE_CXX_STANDARD=20 -DCMAKE_LINKER_TYPE=MOLD \
    -DCMAKE_C_COMPILER_LAUNCHER=ccache -DCMAKE_CXX_COMPILER_LAUNCHER=ccache -DBUILD_TESTING=ON
colcon test --packages-above "${selected[@]}" --packages-ignore hello_world huat_launch
colcon test-result --verbose
