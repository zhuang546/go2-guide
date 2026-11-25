---
name: review-pr
description: In the Go2 Guide repository, use an independent GPT-6.2 Sol subagent when the user asks to review a GitHub PR or to merge it if it passes review.
---

# Review a Pull Request

1. Start a `gpt-6.2-sol` subagent with an independent context (`fork_turns: none`). Give it only the repository location, the PR number or link, and any review requirements specified by the user. If the model is unavailable, tell the user and wait for their decision.
2. The subagent reads the PR description, diff, and available test results on GitHub. It checks whether the changes meet the goal, focusing on regressions, interface incompatibilities, and missing verification for critical behavior. It checks that the PR head commit SHA is the same before and after reading the diff, then returns that SHA and its conclusion. For each blocker, include the file location, the specific impact, and a suggested fix. The subagent's role is limited to review.
3. If there are blockers, the main session presents the findings and lets the user decide how to proceed. If the PR passes and the user explicitly requested a merge, run `gh pr merge <PR> --match-head-commit <SHA>` using a merge method allowed by the repository. If new commits have been added to the PR, review the updated version first. If the user requested review only, return the review conclusion.
4. Once GitHub confirms the merge, clean up only if the PR's source and target repositories and all `origin` fetch and push URLs refer to the same repository. Use the PR's source task branch and a same-named local branch that tracks it on `origin`. If that local branch is checked out, switch to `main` and update it with `git pull --ff-only origin main`. Delete only task branches still pointing to the reviewed SHA, using that SHA as a lease for remote deletion. For HTTPS Git commands, reuse the authenticated CLI login as described in [open-pr](../open-pr/SKILL.md). Preserve any additional work and report the merge and cleanup results.
