# .agent/ — 跨会话协作状态

> 协作契约本体在根目录 **`AGENTS.md`**（「Collaboration & integration」一节）。历史文件（DIARY、旧版 HANDOFF/PLAN/STATE）中引用的「协作契约 §x」指 2026-10 期间口头确立的规则，现按文末映射表对读——历史原文不改写。

## 文件分工

| 文件 | 维护者 | 性质 |
|---|---|---|
| `PLAN.md` | Planner | 当前路线、Milestone、执行队列；只写当前态，历史靠 `git log -- .agent/PLAN.md` 与 Issue 评论 |
| `TASKS.md` | Planner | Issue 本地镜像；权威在 GitHub Issue，冲突以 Issue 为准 |
| `DECISIONS.md` | Planner | 长期决策台账（D-001 起，含 pending）；后续轮次当作长期约束，不重复询问已决事项 |
| `HANDOFF.md` | Executor | 会话交接快照，每会话整体重写（新会话先读这个） |
| `STATE.md` | Executor | 运行事实账本：进行中任务 / 分支 / 阻塞 / CI 事实 / 环境限制 |
| `ENV.md` | 探测 | 环境探测缓存（人工可编辑覆盖）；只放探测结果，耐久规则在 AGENTS.md「Runtime env」 |
| `DIARY/` | Executor | 追加式执行日报（约定见 `DIARY/README.md`），Planner 只读不写 |

## 纪律（详见 AGENTS.md）

- **提交**：代码与 `.agent` 状态提交分离（D-006），但同批 push、不跨逻辑单元积压；只在有新事实时提交状态，无实质变更的轮次不产生 `chore(agent)` 提交。空队列轮不重跑门禁（`build/drive_gates/{last.json,history.jsonl}` 已留痕）。
- **收尾优先**：会话中断的未完收尾（报告未贴、状态未同步、分支未清）由下一轮优先恢复，对照 `HANDOFF.md`「未完成」节。
- **日报漏写不补造**：下一轮如实记录「日报缺失，用 git log + Issue 反推」并据此评估验收可信度。
- **每日循环**（D-012，用户亲选）：Planner 每日验收 + 治理 + 健康看护照常；ready 队列非空且超一轮未领取时提醒用户发起 Execution 会话。汇报不等于提交——无新事实只汇报。

## 历史契约引用映射

| 历史引用 | 含义 | 现归宿 |
|---|---|---|
| 1.1 / 1.4 | 关闭 Issue 归 Planner，Executor 只做状态流转 | AGENTS.md「Roles」 |
| 1.3 | `ready` = 规格完备、可自主执行 | `ready-for-agent` 标签（`docs/agents/triage-labels.md`） |
| 1.7 | 完整执行报告贴入对应 Issue | AGENTS.md「Execution report」 |
| 1.8 | 日报是 Planner 次日验收的输入 | `DIARY/README.md` |
| 1.10 红线 | 不改 CI 拓扑 / 契约 / 控制律 | AGENTS.md「PR … only for」+「Tuning」+ Tests 节的同步要求 |
| 2.2 | 中断后优先恢复收尾 | 本文件「纪律」 |
| 4.1 | 先区分「查询工具挂了」与「图上真没有」 | AGENTS.md「Verification honesty」+「ros2 queries」 |
| 6.1 | 低风险任务拆合由 Planner 自定 | AGENTS.md「Roles」 |
| §9 | 用户研究分支不触碰 | AGENTS.md「Untouchable」 |
