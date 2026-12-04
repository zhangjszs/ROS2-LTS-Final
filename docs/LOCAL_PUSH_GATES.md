# 本地 pre-push 门禁（#126，第一阶段候选）

本入口只用于隔离的软件开发/仿真工作区，不连接实车执行器。仓库版本化的 `scripts/git-hooks/pre-push` 校验待推送 SHA 等于实际 HEAD、拒绝脏工作区和隐藏索引标记、检查工具存在，强制 QUICK/SKIP_BUILD/ALLOW_MISSING_TOOLS/SKIP_SOURCE_WS=0、固定排除包和仓库 colcon defaults；运行 `drive_gates.sh`，任何硬门禁失败均阻断推送。结束后再次确认 HEAD 和工作区。它不是对任意本地进程或 GitHub API 的防篡改安全边界。

## 安装与回滚

先检查 `git config --show-origin --get core.hooksPath`。存在自定义 hook 路径或已有 pre-push 时不要覆盖，保留并人工组合已有检查。
默认 hooks 路径且不存在同名文件时：

```bash
hook="$(git rev-parse --git-path hooks)/pre-push"
test ! -e "$hook" || { echo 'existing hook: do not overwrite'; exit 1; }
install -m 755 scripts/git-hooks/pre-push "$hook"
```

已有 hook 需在本机备份后再集成，回滚时还原备份；若仅安装上述版本，可先核对 `cmp "$hook" scripts/git-hooks/pre-push`，一致才移除该文件。不得删除其他 hook 或全局 hooksPath。回滚不代表有权跳过仓库的云端硬门禁。

## 本地负例与真实验证

```bash
python3 tests/test_pre_push.py -v
bash scripts/lint_shell.sh
# 在已 source 支持的 ROS/工作区、与硬件隔离的干净 checkout 上：
HEAD_SHA=$(git rev-parse HEAD)
ZERO=$(printf '%040d' 0)
printf 'refs/heads/review %s refs/heads/review %s\n' "$HEAD_SHA" "$ZERO" |
  bash scripts/git-hooks/pre-push origin unused
```

最后一条不会实际 push；它应运行真实全量门禁并保留 `build/drive_gates/last.json`、逐门日志、#107 `build/vehicle_state_lease/` JSON。隔离 Mock 自测不能替代这一步。

## CI 覆盖差异（必须保留）

- 本地新增 `vehicle-state-lease` 硬门调用既有 `vehicle_state_lease_smoke.sh`，验证当前代码的 GREEN，不另写安全判据。
- 云端 CI 的 `vehicle_state_lease_red_green.sh` 会临时替换监控源码并重建。不能直接接入普通开发机 pre-push：失败后即使源码恢复，构建产物也可能仍是 RED 版本。仅在可销毁、隔离的 Jazzy 软件工作区运行历史 RED→GREEN；保留 JSON、日志和准确 SHA。
- Lyrical 与 Jazzy 分开建/测，不共享 build/install。#107 及其他安全门禁必须保留精确 SHA 的 Jazzy 证据；本地 GREEN 不等于历史 RED→GREEN。
- GitHub API、Bot、网页合并和 `--no-verify` 不受本地 hook 控制。第一阶段继续使用原 CI；未建立 required checks/rulesets 或等价的 SHA 级强制补偿前，不撤销现有自动全量 CI/Nightly，不把 skipped 当作通过。
- 实车/HIL 未覆盖，不能凭本地或云端软件门禁允许部署。

第二阶段须独立审查规则权限、真实 Lyrical/Jazzy hook、最新 main 集成和回滚证据。本文件不宣称已完成 CI 拆分。
