# Development and Contribution Guide

This document describes the development guidelines and GitHub collaboration workflow for the Go2 Guide Dog project.

This project is developed as part of a Physical AI course. During the initial stage, each functional module will be developed and tested independently, followed by system integration.

## 1. Project Structure

The initial repository structure is organized as follows:

```text
go2-guide-dog/
├── navigation/       # Path planning, obstacle detection and avoidance
├── interaction/      # Speech recognition, dialogue, and speech synthesis
├── integration/      # System integration
├── docs/             # Technical documentation and interface specifications
├── README.md         # Project overview
├── CONTRIBUTING.md   # Development guidelines
└── .gitignore
```

- Each team should primarily work within its assigned directory.
- Internal directory structures may be adjusted as development progresses.
- Changes affecting multiple modules should be discussed with the team in advance.

## 2. Development Environment

The recommended development environment is:

- **Language:** Python
- **OS:** Ubuntu 22.04 (WSL2 is also supported)
- **Robot:** Unitree Go2
- **ROS:** ROS2 Humble (where needed)
- **Python environment management:** `uv` recommended
- **Version control:** Git / GitHub

Different modules may require different dependencies and development environments. A fully unified environment is not required during the initial development stage.

However, each module should document its dependencies and instructions for running the code in a README or other relevant documentation.

## 3. GitHub Collaboration Workflow

### 3.1 Branch Management

The `main` branch should remain stable. New features and fixes should be developed in separate branches.

Example branch names:

- `feat/speech-recognition`
- `feat/obstacle-detection`
- `fix/navigation-error`
- `docs/update-readme`

As a general rule, do not commit directly to `main`.

### 3.2 Basic Development Workflow

**Step 1: Update your local main branch**

```bash
git switch main
git pull origin main
```

**Step 2: Create a feature branch**

```bash
git switch -c feat/your-feature
```

**Step 3: Make changes and commit**

```bash
git add .
git commit -m "feat: add speech recognition"
```

**Step 4: Push your branch to GitHub**

```bash
git push -u origin feat/your-feature
```

**Step 5: Open a Pull Request (PR)**

Create a PR on GitHub describing the changes and the results of testing.

**Step 6: Review and merge**

As a general rule, another team member should review the changes before merging the PR into `main`.

The feature branch may be deleted after merging.

### 3.3 Commit Messages

Use short, descriptive commit messages in English.

Recommended format:

```text
<type>: <description>
```

Common types:

| Type | Description |
|---|---|
| `feat` | New feature |
| `fix` | Bug fix |
| `docs` | Documentation changes |
| `refactor` | Code restructuring |
| `test` | Adding or updating tests |
| `chore` | Environment or maintenance changes |

Examples:

```text
feat: add voice command parser
fix: resolve microphone input error
docs: update installation guide
```

## 4. Issues and Pull Requests

### GitHub Issues

Use GitHub Issues to track development tasks and bugs when appropriate.

Each Issue should ideally include:

- Task objective
- Assigned member
- Completion criteria

### Pull Requests

Each PR should briefly describe:

- What has changed
- How to run or test the changes
- What has been verified
- Any known issues or limitations

Strict review procedures and automated testing are not mandatory during the initial development stage.

## 5. Code and Documentation

- Follow PEP 8 conventions for Python code whenever practical.
- Use clear English names for variables, functions, and files.
- Add comments when the logic is not immediately obvious.
- Keep modules independently testable whenever possible.
- Update dependency files when introducing new libraries.
- Discuss changes to inter-module interfaces with the relevant members and document them under `docs/`.

Do not commit the following files to GitHub:

- Python virtual environments (`.venv/`)
- Cache files (`__pycache__/`)
- API keys or passwords (`.env`, etc.)
- Large model weights or temporary data files

## 6. Robot Testing and Safety

Safety is a priority when testing with the physical Go2 robot.

- Perform initial tests in a controlled, safe environment.
- Confirm how to stop the robot before running motion-related code.
- Use extra caution when running untested movement or navigation code.
- Share important robot-control changes with the team.
- This project is an educational prototype and must not be used as a real-world mobility aid for independent travel by visually impaired users.

## 7. Team Communication

- **Microsoft Teams:** Daily communication, discussions, and progress updates
- **GitHub Issues:** Development tasks and bug tracking
- **GitHub Pull Requests:** Code review and merging changes
- **GitHub Docs / README:** Technical documentation and setup instructions

If you encounter problems or need to make changes affecting other modules, communicate with the team as early as possible.

---

These guidelines are intended for the initial development stage and may be updated as the project progresses through team discussion.