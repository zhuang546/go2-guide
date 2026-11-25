---
name: start-task
description: In the Go2 Guide repository, create a task branch on request, automatically switch from main to a task branch before editing paths that the repository's .gitignore does not exclude, and silently check the current branch before committing or pushing commits.
---

# Start a Task and Check the Branch

## When to Create a Branch

- When the user asks to create a branch, use the name they provide or choose a short name based on the task goal.
- When the user's task involves editing a file or path that `.gitignore` does not exclude, silently check whether the current branch is `main` before editing. If it is, choose a name based on the task and create the branch automatically.

## How to Create a Branch

By default, run `git fetch origin` first. If an HTTPS fetch needs credentials, reuse an existing GitHub CLI login with the command-scoped helper in [open-pr](../open-pr/SKILL.md). Once the fetch succeeds, create and switch to the branch with `git switch --no-track -c <branch-name> origin/main`. Use the user's chosen starting point if they specify one. Preserve existing changes and tell the user the new branch name after switching successfully.

## Before Committing or Pushing

Silently check the current branch before committing or pushing commits. On `main`, suggest creating a task branch first and wait for the user to decide before continuing. On the first push of a task branch, use `git push -u origin <branch-name>` to link it to the remote branch of the same name. For SHA-guarded remote branch deletion after a PR merges, follow [review-pr](../review-pr/SKILL.md).

When preparing to edit files, commit, or push commits, proceed with the requested task if already on a branch other than `main`. Keep the branch check silent. The branch name can differ from the current task's focus.
