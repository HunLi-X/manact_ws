#!/usr/bin/env bash
# 语义化版本打 Tag：patch +0.0.1 / minor +0.1.0 / major +1.0.0
set -euo pipefail

MODE="${1:-patch}"

# 只在默认分支打 Tag，避免特性分支产生版本噪音
current_branch="${CNB_BRANCH:-$(git rev-parse --abbrev-ref HEAD)}"
if [ "$current_branch" != "$CNB_DEFAULT_BRANCH" ]; then
  echo "跳过：当前分支 ${current_branch} 不是默认分支 ${CNB_DEFAULT_BRANCH}"
  exit 0
fi

push_url="https://${CNB_TOKEN_USER_NAME}:${CNB_TOKEN}@${CNB_WEB_HOST}/${CNB_REPO_SLUG}.git"

# 以远端最新 Tag 为准，避免本地引用过期导致版本号回退
git fetch --tags "$push_url" >/dev/null 2>&1 || true
# 无 Tag 时 grep 返回 1，pipefail 下会让整条命令替换失败并静默退出；兜住后交给下方默认值处理
latest="$(git tag -l | grep -E '^v?[0-9]+\.[0-9]+\.[0-9]+$' | sed 's/^v//' | sort -V | tail -n1 || true)"
[ -n "$latest" ] || latest="0.0.0"

major="$(echo "$latest" | cut -d. -f1)"
minor="$(echo "$latest" | cut -d. -f2)"
patch="$(echo "$latest" | cut -d. -f3)"

case "$MODE" in
  patch) patch=$((patch + 1)) ;;
  minor) minor=$((minor + 1)); patch=0 ;;
  major) major=$((major + 1)); minor=0; patch=0 ;;
  *) echo "未知模式: ${MODE}（可选 patch/minor/major）" >&2; exit 1 ;;
esac

new_tag="${major}.${minor}.${patch}"
git tag "$new_tag"
git push "$push_url" "$new_tag"
echo "已打 Tag: ${new_tag}（基于 ${latest}，模式 ${MODE}）"
