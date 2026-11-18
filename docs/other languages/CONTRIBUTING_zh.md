# 开发与贡献指南

本文档规定了 Go2 Guide Dog 项目的基本开发规范，以及使用 GitHub 进行团队协作的流程。

本项目是 Physical AI 课程的小组开发项目。在初期阶段，各功能模块将分别开发和测试，之后再逐步进行系统集成。

## 1. 项目结构

初步的仓库目录结构如下：

```text
go2-guide-dog/
├── navigation/       # 路线规划、障碍物检测与避障
├── interaction/      # 语音识别、自然语言交互与语音合成
├── integration/      # 系统集成
├── docs/             # 技术文档与模块接口说明
├── README.md         # 项目介绍
├── CONTRIBUTING.md   # 开发指南
└── .gitignore
```

- 各小组主要在自己负责的目录中进行开发。
- 各模块内部的目录结构可以根据开发进度灵活调整。
- 如果修改涉及多个模块，应提前与相关组员沟通。

## 2. 开发环境

推荐采用以下开发环境：

- **编程语言：** Python
- **操作系统：** Ubuntu 22.04（也可以使用 WSL2）
- **机器人：** Unitree Go2
- **ROS：** ROS2 Humble（按模块需求使用）
- **Python 环境管理：** 推荐 `uv`
- **版本控制：** Git / GitHub

不同模块可能需要不同的依赖库和运行环境。在开发初期，不要求所有模块使用完全一致的环境。

但各模块应在 README 或相关文档中说明依赖关系和运行方法。

## 3. GitHub 协作流程

### 3.1 分支管理

`main` 分支用于保存稳定版本。新功能开发和问题修复应在独立分支中进行。

分支命名示例：

- `feat/speech-recognition`
- `feat/obstacle-detection`
- `fix/navigation-error`
- `docs/update-readme`

原则上不要直接向 `main` 分支提交代码。

### 3.2 基本开发流程

**Step 1：更新本地 main 分支**

```bash
git switch main
git pull origin main
```

**Step 2：创建功能分支**

```bash
git switch -c feat/your-feature
```

**Step 3：修改代码并提交**

```bash
git add .
git commit -m "feat: add speech recognition"
```

**Step 4：推送到 GitHub**

```bash
git push -u origin feat/your-feature
```

**Step 5：创建 Pull Request（PR）**

在 GitHub 上创建 PR，简要说明修改内容以及测试结果。

**Step 6：代码检查与合并**

原则上由另一位组员检查修改内容，确认后合并到 `main` 分支。

合并完成后，可以删除不再需要的功能分支。

### 3.3 Commit 信息规范

使用简短、清晰的英语描述提交内容。

推荐格式：

```text
<type>: <description>
```

常用类型：

| Type | 含义 |
|---|---|
| `feat` | 新增功能 |
| `fix` | 修复 Bug |
| `docs` | 修改文档 |
| `refactor` | 重构或整理代码 |
| `test` | 添加或修改测试 |
| `chore` | 开发环境或维护相关修改 |

示例：

```text
feat: add voice command parser
fix: resolve microphone input error
docs: update installation guide
```

## 4. Issues 与 Pull Requests

### GitHub Issues

根据需要使用 GitHub Issues 管理开发任务和 Bug。

每个 Issue 尽量包含：

- 任务目标
- 负责人
- 完成条件

### Pull Requests

创建 PR 时，应简要说明：

- 修改了什么
- 如何运行或测试
- 已确认的功能
- 尚未解决的问题（如有）

开发初期不强制要求复杂的审核流程或自动化测试。

## 5. 代码与文档规范

- Python 代码尽量遵循 PEP 8 规范。
- 文件名、函数名、变量名使用清晰的英语。
- 对不容易理解的代码逻辑添加必要注释。
- 尽可能保证各模块能够独立运行和测试。
- 新增依赖库时，及时更新相关依赖配置文件。
- 修改模块间的输入输出接口时，应与相关组员沟通，并在 `docs/` 中记录。

原则上不要向 GitHub 提交以下文件：

- Python 虚拟环境（`.venv/`）
- 缓存文件（`__pycache__/`）
- API Key、密码等敏感信息（`.env` 等）
- 大型模型权重和临时数据文件

## 6. 机器人测试与安全

使用 Go2 实机进行测试时，必须优先考虑安全问题。

- 初期测试应在周围环境安全、可控的场所进行。
- 运行运动控制代码前，必须确认机器人的停止方法。
- 对未经验证的运动控制或导航代码，应特别谨慎。
- 涉及机器人控制的重要修改，应及时通知其他组员。
- 本项目仅为教学用途的原型系统，不得作为视障人士实际独立出行的辅助设备。

## 7. 团队沟通

- **Microsoft Teams：** 日常交流、技术讨论与进度共享
- **GitHub Issues：** 开发任务与 Bug 管理
- **GitHub Pull Requests：** 代码审核与合并
- **GitHub Docs / README：** 技术文档与运行方法记录

遇到问题或需要修改其他模块时，请尽早与相关组员沟通。

---

本指南是项目初期的基本规范，之后可以根据实际开发情况，通过小组讨论进行调整和更新。