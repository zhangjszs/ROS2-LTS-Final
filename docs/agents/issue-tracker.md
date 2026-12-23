# Issue tracker: GitHub

Issues and specs for this repo live as GitHub issues. Use the `gh` CLI for all operations.

## Conventions

- **Create an issue**: `gh issue create --title "..." --body "..."`. Use a heredoc for multi-line bodies.
- **Read an issue**: `gh issue view <number> --comments`, filtering comments by `jq` and also fetching labels.
- **List issues**: `gh issue list --state open --json number,title,body,labels,comments --jq '[.[] | {number, title, body, labels: [.labels[].name], comments: [.comments[].body]}]'` with appropriate `--label` and `--state` filters.
- **Comment on an issue**: `gh issue comment <number> --body "..."`
- **Apply / remove labels**: `gh issue edit <number> --add-label "..."` / `--remove-label "..."`
- **Close**: `gh issue close <number> --comment "..."` — per AGENTS.md, closing is the Planner's call; the Executor only transitions states and files reports.

Infer the repo from `git remote -v`; `gh` does this automatically when run inside a clone.

## Pull requests

External PRs are **not** a triage surface here (solo-admin repo). PRs themselves are exceptional per AGENTS.md ("Collaboration & integration"): only for major architecture / safety-critical / breaking changes or work the Planner must review pre-merge. When one is warranted, use the `gh pr view|create|comment|merge` equivalents — and delete the merged temp branch (local + remote) afterwards. GitHub shares one number space across issues and PRs, so a bare `#42` may be either: resolve with `gh pr view 42` and fall back to `gh issue view 42`.

## When a skill says "publish to the issue tracker"

Create a GitHub issue — for genuinely tracked work (reproducible defects, user decisions, milestones), not to record a development action (AGENTS.md).

## When a skill says "fetch the relevant ticket"

Run `gh issue view <number> --comments`.
