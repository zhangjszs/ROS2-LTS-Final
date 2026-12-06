#!/usr/bin/env bash
# ==============================================================================
# 文档与 CMake 工程约束机检（将 AGENTS.md / CLAUDE.md 中的机械化规则代码化）
#
# 四段必查：
#   [1/4] Markdown 相对链接完整性（全仓库 git 跟踪的 *.md）
#   [2/4] docs/README.md 索引覆盖率（docs/*.md 顶层文档须全部登记）
#   [3/4] CMake target-based 约定：
#         - 禁止 ROS 2 核心/消息包使用旧式 ${rclcpp_LIBRARIES}/${*_msgs_LIBRARIES}/
#           ${tf2*_LIBRARIES}/${ament_*_LIBRARIES} 及其 *_INCLUDE_DIRS；
#         - 禁止 ament_add_gtest 直接重编译 src/*.cpp 业务源码（须链接库目标）；
#         - 含 C++ 编译目标的包须声明 CMAKE_CXX_STANDARD 20。
#   [4/4] 活跃 ROS 2 文档不得残留 ROS 1 运行命令（roslaunch / roscore / catkin_make 等；
#         历史迁移基线与日报目录按显式白名单豁免）。
#
# 用法：
#   bash scripts/lint_docs_and_cmake.sh            # 检查当前仓库
#   bash scripts/lint_docs_and_cmake.sh --selftest # 确定性负样本自测（注入违规必判红）
# ==============================================================================
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
WORKSPACE_ROOT="$(cd "${SCRIPT_DIR}/.." && pwd)"

MODE="check"
for arg in "$@"; do
    case "${arg}" in
        --selftest) MODE="selftest" ;;
        *)
            echo "用法: bash scripts/lint_docs_and_cmake.sh [--selftest]" >&2
            exit 2
            ;;
    esac
done

run_checks_on_root() {
    local target_root="$1"
    python3 - "${target_root}" <<'PY'
import glob
import os
import re
import subprocess
import sys

root = os.path.abspath(sys.argv[1])
os.chdir(root)

errors = []


def list_md_files():
    if os.path.isdir(os.path.join(root, ".git")):
        out = subprocess.check_output(["git", "ls-files", "*.md"], text=True)
        return sorted(p for p in out.splitlines() if os.path.isfile(p))
    found = []
    for dirpath, dirnames, filenames in os.walk("."):
        dirnames[:] = [d for d in dirnames if d not in (".git", "build", "install", "log")]
        for fn in filenames:
            if fn.endswith(".md"):
                found.append(os.path.normpath(os.path.join(dirpath, fn)))
    return sorted(found)


md_files = list_md_files()

# ------------------------------------------------------------------------------
# [1/4] Markdown relative link integrity
# ------------------------------------------------------------------------------
link_re = re.compile(r"\[([^\]]*)\]\(([^)]+)\)")
broken_links = []
for md in md_files:
    with open(md, encoding="utf-8", errors="replace") as f:
        in_code = False
        for lineno, line in enumerate(f, 1):
            if line.lstrip().startswith("```"):
                in_code = not in_code
                continue
            if in_code:
                continue
            for m in link_re.finditer(line):
                target = m.group(2).strip().split()[0]
                if target.startswith(("http://", "https://", "mailto:", "#")):
                    continue
                path_part = target.split("#")[0]
                if not path_part:
                    continue
                resolved = os.path.normpath(os.path.join(os.path.dirname(md), path_part))
                if not os.path.exists(resolved):
                    broken_links.append(f"{md}:{lineno} -> {target} (not found: {resolved})")

if broken_links:
    errors.append("[1/4] Markdown 相对链接失效:\n  " + "\n  ".join(broken_links))
else:
    print(f"✔ [1/4] Markdown links clean ({len(md_files)} files)")

# ------------------------------------------------------------------------------
# [2/4] docs/README.md index completeness
# ------------------------------------------------------------------------------
docs_index = os.path.join("docs", "README.md")
if os.path.isfile(docs_index):
    with open(docs_index, encoding="utf-8", errors="replace") as f:
        index_text = f.read()
    top_docs = sorted(
        os.path.basename(p)
        for p in md_files
        if os.path.dirname(p) == "docs" and os.path.basename(p) != "README.md"
    )
    missing_docs = [name for name in top_docs if name not in index_text]
    if missing_docs:
        errors.append(
            "[2/4] docs/README.md 漏登顶层文档:\n  " + "\n  ".join(f"docs/{n}" for n in missing_docs)
        )
    else:
        print(f"✔ [2/4] docs/README.md index complete ({len(top_docs)} top-level docs)")
else:
    print("⚠ [2/4] docs/README.md absent, skipping index check")

# ------------------------------------------------------------------------------
# [3/4] CMake target-based conventions
# ------------------------------------------------------------------------------
cmake_files = sorted(glob.glob(os.path.join("src", "**", "CMakeLists.txt"), recursive=True))
forbidden_cmake_var = re.compile(
    r"\$\{(?:rclcpp|rclcpp_components|common_msgs|autodrive_msgs|"
    r"[a-z0-9_]+_msgs|tf2(?:_[a-z0-9_]+)?|ament_[a-z0-9_]+)_(?:LIBRARIES|INCLUDE_DIRS)\}"
)
cmake_violations = []
for cm in cmake_files:
    with open(cm, encoding="utf-8", errors="replace") as f:
        raw = f.read()
    # Strip comments line-by-line
    stripped_lines = [line.split("#", 1)[0] for line in raw.splitlines()]
    for lineno, line in enumerate(stripped_lines, 1):
        m = forbidden_cmake_var.search(line)
        if m:
            cmake_violations.append(f"{cm}:{lineno}: 禁用旧式变量 {m.group(0)}（改用 target::namespace）")
    joined = "\n".join(stripped_lines)
    for m in re.finditer(r"ament_add_gtest\s*\(([^)]*)\)", joined, re.DOTALL):
        args = m.group(1)
        if re.search(r"(?:^|\s)src/[^\s)]+\.cpp\b", args):
            cmake_violations.append(
                f"{cm}: ament_add_gtest 禁止直接重编译 src/*.cpp 业务源码，请链接库目标"
            )
    if re.search(r"\b(?:add_library|add_executable)\s*\(", joined):
        if not re.search(r"CMAKE_CXX_STANDARD\s+20\b", joined) and not re.search(
            r"cxx_std_20\b", joined
        ):
            cmake_violations.append(f"{cm}: C++ 包缺少 CMAKE_CXX_STANDARD 20 / cxx_std_20 声明")

if cmake_violations:
    errors.append("[3/4] CMake 现代约定违规:\n  " + "\n  ".join(cmake_violations))
else:
    print(f"✔ [3/4] CMake target-based & C++20 conventions clean ({len(cmake_files)} packages)")

# ------------------------------------------------------------------------------
# [4/4] No stale ROS 1 commands in active ROS 2 docs
# ------------------------------------------------------------------------------
ros1_exempt_exact = {
    "docs/MIGRATION_BASELINE.md",
    "docs/DEFECT_DIFFERENTIAL.md",
    "docs/BUILD_OPTIMIZATION.md",
    "docs/CPP20_REFACTORING_ROADMAP.md",
    "src/planning/urinay/README.md",
}
ros1_cmd_re = re.compile(r"\b(?:roslaunch|catkin_make|catkin_build|rostopic|rosnode)\b")
ros1_violations = []
for md in md_files:
    if md in ros1_exempt_exact or md.startswith(".agent/DIARY/"):
        continue
    with open(md, encoding="utf-8", errors="replace") as f:
        for lineno, line in enumerate(f, 1):
            m = ros1_cmd_re.search(line)
            if m:
                ros1_violations.append(f"{md}:{lineno}: 残留 ROS 1 命令 '{m.group(0)}'")

if ros1_violations:
    errors.append("[4/4] 活跃文档残留 ROS 1 命令:\n  " + "\n  ".join(ros1_violations))
else:
    print(f"✔ [4/4] No stale ROS 1 commands in active docs ({len(md_files)} files)")

if errors:
    print("\n✘ lint_docs_and_cmake 失败：", file=sys.stderr)
    for err in errors:
        print(err, file=sys.stderr)
    sys.exit(1)
PY
}

if [ "${MODE}" = "selftest" ]; then
    tmp_dir="$(mktemp -d "${WORKSPACE_ROOT}/build/lint_docs_selftest.XXXXXX")"
    trap 'rm -rf "${tmp_dir}"' EXIT

    # Build a clean minimal fixture first -> must PASS
    mkdir -p "${tmp_dir}/docs" "${tmp_dir}/src/pkg_a/src" "${tmp_dir}/src/pkg_a/test"
    printf '# Docs\n- [A](A.md)\n' >"${tmp_dir}/docs/README.md"
    printf '# A\nUse `ros2 launch pkg_a a.launch.py`.\n' >"${tmp_dir}/docs/A.md"
    cat >"${tmp_dir}/src/pkg_a/CMakeLists.txt" <<'EOF'
set(CMAKE_CXX_STANDARD 20)
add_library(pkg_a_lib src/a.cpp)
target_link_libraries(pkg_a_lib rclcpp::rclcpp)
ament_add_gtest(test_a test/test_a.cpp)
target_link_libraries(test_a pkg_a_lib)
EOF
    run_checks_on_root "${tmp_dir}" >/dev/null

    # Negative 1: broken markdown link
    printf '[broken](does_not_exist.md)\n' >>"${tmp_dir}/docs/A.md"
    if run_checks_on_root "${tmp_dir}" >/dev/null 2>&1; then
        echo "✘ selftest failed: broken link was not caught" >&2
        exit 1
    fi
    printf '# A\nUse `ros2 launch pkg_a a.launch.py`.\n' >"${tmp_dir}/docs/A.md"

    # Negative 2: unregistered docs/*.md
    printf '# Unregistered\n' >"${tmp_dir}/docs/B.md"
    if run_checks_on_root "${tmp_dir}" >/dev/null 2>&1; then
        echo "✘ selftest failed: unregistered doc was not caught" >&2
        exit 1
    fi
    rm -f "${tmp_dir}/docs/B.md"

    # Negative 3: legacy ${rclcpp_LIBRARIES}
    printf 'target_link_libraries(pkg_a_lib ${rclcpp_LIBRARIES})\n' >>"${tmp_dir}/src/pkg_a/CMakeLists.txt"
    if run_checks_on_root "${tmp_dir}" >/dev/null 2>&1; then
        echo "✘ selftest failed: legacy rclcpp_LIBRARIES was not caught" >&2
        exit 1
    fi

    # Negative 4: ament_add_gtest recompiling src/*.cpp
    cat >"${tmp_dir}/src/pkg_a/CMakeLists.txt" <<'EOF'
set(CMAKE_CXX_STANDARD 20)
add_library(pkg_a_lib src/a.cpp)
ament_add_gtest(test_a test/test_a.cpp src/a.cpp)
EOF
    if run_checks_on_root "${tmp_dir}" >/dev/null 2>&1; then
        echo "✘ selftest failed: ament_add_gtest src/*.cpp recompile was not caught" >&2
        exit 1
    fi
    cat >"${tmp_dir}/src/pkg_a/CMakeLists.txt" <<'EOF'
set(CMAKE_CXX_STANDARD 20)
add_library(pkg_a_lib src/a.cpp)
target_link_libraries(pkg_a_lib rclcpp::rclcpp)
EOF

    # Negative 5: stale ROS 1 command
    printf 'Run `roslaunch pkg_a a.launch`.\n' >>"${tmp_dir}/docs/A.md"
    if run_checks_on_root "${tmp_dir}" >/dev/null 2>&1; then
        echo "✘ selftest failed: stale roslaunch command was not caught" >&2
        exit 1
    fi

    echo "✔ lint_docs_and_cmake selftest passed (1 clean + 5 negative cases)"
    exit 0
fi

run_checks_on_root "${WORKSPACE_ROOT}"
