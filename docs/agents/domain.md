# Domain Docs

How the engineering skills should consume this repo's domain documentation when exploring the codebase.

## Before exploring, read these

- **`docs/README.md`** — the engineering-docs index. Start here, then open only the docs relevant to your topic.
- Topic authorities: interface topics/QoS/units → `docs/INTERFACE_CONTRACT.md`; Core/ROS boundary decision → `docs/CORE_ROS_BOUNDARY_ADR.md`; tuning freeze protocol → `docs/MPC_TUNING_FREEZE.md`.
- **`.agent/DECISIONS.md`** — long-term decision ledger (D-001+). Treat adopted decisions as standing constraints: don't re-invent or re-ask settled direction.

If a referenced file doesn't exist, **proceed silently**. Don't flag its absence; don't suggest creating it upfront. The `/domain-modeling` skill (reached via `/grill-with-docs` and `/improve-codebase-architecture`) creates a root `CONTEXT.md` glossary lazily when terms or decisions actually get resolved.

## File structure

This repo is **single-context**. There is no `CONTEXT.md` and no `docs/adr/` directory yet; adopted ADRs live as top-level files under `docs/` and are indexed in `docs/README.md`:

```
/
├── AGENTS.md                    # agent 工程契约（协作/集成/构建/验证）
├── CLAUDE.md                    # 架构与领域上下文
├── docs/                        # 工程文档（README.md 为索引）
│   ├── INTERFACE_CONTRACT.md    # 接口契约单一权威
│   ├── CORE_ROS_BOUNDARY_ADR.md # 已采纳 ADR
│   └── ...
└── src/
```

## Use the vocabulary the project actually uses

There is no glossary yet. When your output names a domain concept (in an issue title, a refactor proposal, a hypothesis, a test name), use the terms as defined in `CLAUDE.md` ("Key Design Details") and `docs/INTERFACE_CONTRACT.md` — e.g. `pathlimits`, `contract::makeQoS`, cone color/size semantics. Don't drift to synonyms.

If the concept you need isn't defined anywhere, that's a signal: either you're inventing language the project doesn't use (reconsider) or there's a real gap (note it for `/domain-modeling`).

## Flag decision conflicts

If your output contradicts an adopted decision (an entry in `docs/CORE_ROS_BOUNDARY_ADR.md` or `.agent/DECISIONS.md`), surface it explicitly rather than silently overriding:

> _Contradicts D-015 (defer mapper/ESKF/factor-graph), but worth reopening because…_
