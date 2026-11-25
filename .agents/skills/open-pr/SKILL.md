---
name: open-pr
description: When the user asks to open a GitHub PR in the Go2 Guide repository, commit and push the changes, then create or update the PR in the current session.
---

# Open a Pull Request

1. Follow the commit and push rules in [start-task](../start-task/SKILL.md) to check the current branch. Use the current task branch as the source and default the target to `main`. Commit only the changes for this task, preserving unrelated staged and working tree changes.
2. Reuse a valid GitHub CLI login. If login is needed, run `GH_PROMPT_DISABLED=1 gh auth login --hostname github.com --git-protocol https --web`, show the user the device authorization URL and one-time code, and wait for authorization. For HTTPS Git commands that need credentials, use `gh auth git-credential` as a command-scoped helper with the same CLI configuration. Reuse the login for the rest of the PR workflow.
3. Before pushing, check all commits and the full diff the PR will contain. If you find unrelated changes, let the user decide what to include before proceeding. Once the scope is confirmed, push the task branch to the branch of the same name on `origin`.
4. Use the actual diff to write a short title and description covering the goal, changes, verification results, and anything still to verify. Reuse an open PR with the same source and target branches, and update the relevant details if the scope or verification results have changed. Otherwise, use `gh pr create` with the source branch, target branch, title, and description explicitly specified. Return the PR number and link.
