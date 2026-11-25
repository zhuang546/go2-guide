---
name: review-pr
description: In the Go2 Guide repository, use an independent GPT-6.2 Sol subagent when the user asks to review a GitHub PR or to merge it if it passes review.
---

# Review a Pull Request

1. Start the first review with a `gpt-6.2-sol` subagent in an independent context (`fork_turns: none`). Give it only the repository location, PR number or link, and the user's review requirements. If the model is unavailable, ask the user how to proceed. Reuse the reviewer for follow-ups on the same PR. Give a replacement reviewer the last reviewed SHA, findings, and user decisions.
2. Keep the review read-only. Have the subagent read the PR description, diff, and available test results. For follow-ups, focus on previous findings and issues introduced by new commits. Block only on concrete issues that break the intended demo workflow or pose a clear safety risk. Leave rare edge cases to the main agent and user as they arise. Check that the head SHA matches before and after reading the diff. Return that SHA and the conclusion, with each blocker's location, impact, and suggested fix.
3. Report the conclusion and let the user decide how to handle blockers. If the review passes and the user explicitly requested a merge, use `gh pr merge <PR> --match-head-commit <SHA>` with an allowed merge method and report the result. If the head changes, review the new version before merging.
4. Once GitHub confirms the PR merged into `main`, switch back to `main` if the PR's task branch is checked out, then run `git pull --ff-only origin main`.
