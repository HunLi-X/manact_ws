# 版本与发布规范

发布只有一条入口：**Tag 推送**。所有版本号都从 Tag 名派生，仓库里不存版本文件、CI 不自造版本号。

```
提交到 main（push）
  └─ main.push / auto tag：按 Conventional Commits 规则打 Tag（X.Y.Z），只打 Tag，不构建不发布
       └─ Tag 推送 → tag_push：校验 Tag → changelog → 创建 Release → 构建并推送镜像
手动打 Tag（中版本 / 大版本）────────────┘（同一条流水线，不区分来源）
```

Tag 名沿用仓库既有格式：不加 `v` 前缀，形如 `0.0.3`、`0.2.0`、`1.0.0`（`v1.0.0` 也能被识别，但不推荐）。

## 提交格式（Conventional Commits）

`<type>(<scope>): <描述>`，类型到升版幅度的映射写在 `.cnb/release-rules.json`：

| 提交 | 升版 | 示例 |
| --- | --- | --- |
| 破坏性变更（`BREAKING CHANGE:` 或 `!`） | major（+1.0.0） | `feat(web)!: 移除旧接口` |
| `feat` | minor（+0.1.0） | `feat(motion): 新增挥手动作` |
| `fix` / `perf` | patch（+0.0.1） | `fix(ci): 修复空 Tag 静默失败` |
| 其它（`docs` / `chore` / `refactor` / 合并提交等） | patch（+0.0.1） | `docs: 更新 README` |

一次提交就升一个版本，所以每条提交都对应一个 Tag —— 提交信息不规范时只会得到 patch 版本。

## 手工升版

中版本 / 大版本直接在本地打 Tag 推送：

```bash
git tag 0.2.0 && git push origin 0.2.0   # 中版本
git tag 1.0.0 && git push origin 1.0.0   # 大版本，会额外重建 CodeWiki
```

回滚重发就先删再推：

```bash
git push origin :0.2.0 && git push origin 0.2.0
```

Tag 页面（仓库 `-/tags`）手动创建 Tag 效果相同：只要 Tag 被推上来，`tag_push` 流水线就照常跑，
发布入口不区分自动还是手动。

`tag_push` 流水线第一步会用 `^[0-9]+\.[0-9]+\.[0-9]+$` 校验 Tag（去掉可选的 `v` 前缀后），不合规直接失败。

## 版本号怎么用

| 位置 | 取值方式 |
| --- | --- |
| Release 标题 / 正文 | `$VERSION`（Tag 名去 `v` 前缀），正文由 `.cnb/release-note-template.md` 渲染 + changelog 拼接 |
| 镜像标签 | `web-mock:<VERSION>`、`web-robot:<VERSION>`，同时打 `latest` |
| 容器内 APP_VERSION | `docker build --build-arg APP_VERSION=<VERSION>`，Dockerfile 里 `ARG APP_VERSION` → `ENV APP_VERSION` |
| Web 面板页脚 | 前端取 `/api/version`，后端读环境变量 `APP_VERSION` 返回 |

源码里没有版本数字：改版本只改 Tag。

例外：`src/g1_yolo_nav_py/{package.xml,setup.py}` 与 `__init__.py` 里的 `0.1.0` 是 ROS 功能包的包版本元数据
（`colcon build` 要用），与产品版本相互独立，不随 Tag 改动。

## CodeWiki

`tag_push` 里的 codewiki 阶段只在 Tag 匹配 `^[1-9][0-9]*\.0\.0$` 时执行（`1.0.0`、`2.0.0` 这类大版本），
中版本与 patch 版本跳过，避免每次发布都跑 10h 的重任务。

## 排查

- **没打 Tag**：看 `main.push` 的 `auto tag` 任务日志。版本以已有 Tag 为基线累加（当前最新 `0.0.2`，下个 patch 是 `0.0.3`）；仓库一个 Tag 都没有时首次发版是 `1.0.0`。Tag 格式由 `tagFormat` 决定，改为 `v${version}` 会让 `0.0.2` 之后的版本号重新从 `v1.0.0` 起算，别随意改。
- **Release 没生成**：看 `resolve version` 是否失败；Tag 名不合规会直接退出。
- **changelog 为空**：仓库首个 Tag 不生成 changelog，从第二个 Tag 开始才有。
