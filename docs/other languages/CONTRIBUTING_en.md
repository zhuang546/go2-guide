# Development and Contribution Guide

This guide describes the development rules for Go2 Guide Dog and how the team works together using Codex Skills.

This is a team project for a Physical AI course. In the initial stage, each feature is implemented and verified independently before system integration.

## 1. Project Structure

The planned repository layout is:

```text
go2-guide/
├── .agents/skills/   # Codex development Skills
├── navigation/       # Path planning, obstacle detection, and avoidance
├── interaction/      # Speech recognition, dialogue, and speech synthesis
├── integration/      # Module integration
├── docs/             # Development guide, technical docs, and interface specifications
├── README.md         # Project overview
└── .gitignore
```

- Each team works in its assigned directory.
- Directory layouts can change as development progresses.
- Discuss changes that affect multiple modules with the team in advance.

## 2. Development Environment

The project uses the following development environment as a starting point:

- **Language** — Python
- **OS** — Ubuntu 22.04 (WSL2 is also supported)
- **Robot** — Unitree Go2
- **ROS** — ROS2 Humble (where needed)
- **Python environment management** — `uv` recommended
- **Version control** — Git and GitHub

Modules can use different libraries and runtime environments during early development. Document how to run each module and what it depends on in a README or other relevant documentation.

## 3. Collaborating with Codex Skills

Open this repository in Codex and provide a Skill name and request, as shown below. Set up Git and the GitHub CLI (`gh`), and authenticate with your own GitHub account.

Develop features and fixes on a task branch and bring them into `main` through a pull request (PR).

### 3.1 Start a Task

Ask [start-task](../../.agents/skills/start-task/SKILL.md) to create a task branch. You can then ask Codex to implement the change in the same conversation.

```text
$start-task Create a task branch for confirming the destination by voice.
```

### 3.2 Create or Update a PR

Once the changes are ready, the usual workflow is to ask Codex to open the PR, review it, and merge it if it passes, all in one message.

```text
Use $open-pr to open a PR targeting main for these changes, then use $review-pr to review it. Merge it if it passes.
```

To create or update the PR only, ask [open-pr](../../.agents/skills/open-pr/SKILL.md) in the same conversation.

```text
$open-pr Open a PR to bring these changes into main.
```

Codex returns the PR number and link. If it asks which changes to include, specify the scope of the PR.

### 3.3 Review and Merge a PR

Give [review-pr](../../.agents/skills/review-pr/SKILL.md) the PR number or link. Say whether you want a review only or a merge if it passes.

```text
$review-pr Review PR #12.
$review-pr Review PR #12 and merge it if it passes.
```

If the review finds issues, use the findings to decide how to proceed. After making fixes, run `$open-pr` on the same branch to update the PR, then request another review using the same number.

## 4. Code and Documentation

- Follow PEP 8 conventions for Python code.
- Use clear English names for functions, variables, and files.
- Add comments where needed for complex logic.
- Keep modules independently testable whenever possible.
- Update dependency files when adding libraries.
- Discuss changes to inter-module inputs and outputs with the relevant teammates and document them under `docs/`.
- Write concise English commit messages that describe the change. The recommended format is `<type>: <description>`, with types such as `feat`, `fix`, `docs`, `refactor`, `test`, and `chore`.

As a rule, keep the following files out of GitHub commits:

- Python virtual environments (`.venv/`)
- Cache files (`__pycache__/`)
- API keys and passwords (for example, in `.env`)
- Large model weights and temporary data

## 5. Robot Testing and Safety

Prioritize safety when working with the physical Go2 robot.

- Run initial tests in a safe environment.
- Confirm how to stop the robot before moving it.
- Use particular care when running unverified motion or navigation code on the robot.
- Share important robot-control changes with the team.
- This project is an educational prototype and must not be used to support independent travel by people with visual impairments.

## 6. Team Communication

Discuss work in person when working together. Use Slack for online communication and discussion, and to share tasks, bugs, progress, and review results.

Share changes or problems that affect other modules early. Keep technical information and run instructions for future reference in the repository's `docs/` directory or README.

---

These guidelines apply to the initial development stage. The team will update them as development progresses.
