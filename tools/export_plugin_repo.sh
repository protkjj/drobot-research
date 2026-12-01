#!/bin/bash
# 플러그인 네 패키지만 담은 저장소(drobot_nav2)를 이 저장소에서 만들어 낸다 — 한 방향 내보내기.
#
#   tools/export_plugin_repo.sh [브랜치 = kangjun] [출력 폴더 = ~/.cache/drobot_nav2_export]
#
# 무엇을 하나
#   이 저장소를 그 브랜치만 복제해, git filter-repo 로 아래 경로의 이력만 남긴다.
#     src/drobot_msgs/ · src/drobot_nav2_plugins/ · src/drobot_costmap_2_5d/ · src/drobot_hybrid_planner/
#         -> 새 저장소 루트의 같은 이름 폴더
#     release/drobot_nav2/ (README.md · LICENSE · .github/)
#         -> 새 저장소의 루트
#   src/drobot_hybrid_planner/scripts/ 는 이력에서도 뺀다 (맵 생성 스크립트와 그 맵 1.4 MB —
#   2026-12-01 에 benchmark/test_maps/ 로 옮겼다).
#
# 약속
#   - 원본은 이 저장소다. drobot_nav2 는 손으로 고치지 않는다. 거기에만 있는 커밋이 생기면 다음 내보내기가
#     이어 붙지 않는다 (아래의 '이어 붙는가' 검사가 알려 준다).
#   - 늘 같은 브랜치에서 내보낸다. 같은 입력이면 같은 커밋 해시가 나오므로, 다시 내보낸 것은 앞의 것 뒤에
#     이어 붙는다 (fast-forward). 브랜치를 바꾸면 병합 커밋이 달라져 이어 붙지 않을 수 있다.
#   - 이 브랜치의 지난 커밋을 고쳐 쓰면(rebase · amend) 해시가 바뀐다 — 하지 말 것.
#
# 올리는 것은 이 스크립트가 하지 않는다. 끝에 찍어 주는 명령으로 직접 한다.
#
# 필요한 것: git-filter-repo (pip install git-filter-repo). PATH 에 없으면 FILTER_REPO=<경로> 로 준다.
# 큰 저장소라도 가볍다 — 복제는 같은 디스크의 하드링크이고, 걸러 내는 것은 커밋 220 여 개의 경로 목록뿐이다.
set -euo pipefail

BRANCH=${1:-kangjun}
OUT=${2:-$HOME/.cache/drobot_nav2_export}
REPO=$(git -C "$(dirname "$0")/.." rev-parse --show-toplevel)
FILTER_REPO=${FILTER_REPO:-git-filter-repo}
PACKAGES="drobot_msgs drobot_nav2_plugins drobot_costmap_2_5d drobot_hybrid_planner"
ROOT_DIR=release/drobot_nav2

command -v "$FILTER_REPO" > /dev/null || {
  echo "git-filter-repo 가 없다. pip install git-filter-repo 로 깔거나 FILTER_REPO=<경로> 로 알려 줄 것." >&2; exit 1; }
SRC=$(git -C "$REPO" rev-parse --verify "$BRANCH^{commit}")
case "$OUT" in "$REPO"|"$REPO"/*) echo "출력 폴더는 이 저장소 밖이어야 한다: $OUT" >&2; exit 1;; esac

rm -rf "$OUT"
git clone -q --no-tags --single-branch --branch "$BRANCH" "$REPO" "$OUT"
# 막 만든 복제본이라 --force 가 안전하다 (하드링크 복제는 filter-repo 가 '새 복제본' 으로 보지 않는다).
cd "$OUT"
"$FILTER_REPO" --force --quiet --filename-callback '
if filename.startswith(b"src/drobot_hybrid_planner/scripts/"):
    return None
for pkg in (b"drobot_msgs/", b"drobot_nav2_plugins/", b"drobot_costmap_2_5d/", b"drobot_hybrid_planner/"):
    if filename.startswith(b"src/" + pkg):
        return filename[len(b"src/"):]
if filename.startswith(b"release/drobot_nav2/"):
    return filename[len(b"release/drobot_nav2/"):]
return None
'
cd "$REPO"
git -C "$OUT" branch -q -m main

# ---- 확인: 내보낸 끝이 원본과 같은가 ----
bad=0
for pkg in $PACKAGES; do
  a=$(git -C "$REPO" rev-parse "$SRC:src/$pkg"); b=$(git -C "$OUT" rev-parse "main:$pkg")
  [ "$a" = "$b" ] || { echo "다르다: src/$pkg ($a) != $pkg ($b)" >&2; bad=1; }
done
for f in $(git -C "$REPO" ls-tree -r --name-only "$SRC" -- "$ROOT_DIR" | sed "s#^$ROOT_DIR/##"); do
  a=$(git -C "$REPO" rev-parse "$SRC:$ROOT_DIR/$f"); b=$(git -C "$OUT" rev-parse "main:$f")
  [ "$a" = "$b" ] || { echo "다르다: $ROOT_DIR/$f != $f" >&2; bad=1; }
done
extra=$(git -C "$OUT" ls-tree --name-only main | grep -v -x -E "$(echo $PACKAGES | tr ' ' '|')|README.md|LICENSE|\.github" || true)
[ -z "$extra" ] || { echo "루트에 뜻밖의 것이 있다: $extra" >&2; bad=1; }
[ "$bad" = 0 ] || { echo "내보내기가 원본과 맞지 않는다 — 올리지 말 것." >&2; exit 1; }

echo "원본   : $BRANCH $(git -C "$REPO" rev-parse --short "$SRC")"
echo "내보냄 : $OUT · main $(git -C "$OUT" rev-parse --short main) · 커밋 $(git -C "$OUT" rev-list --count main) 개"
echo "         파일 $(git -C "$OUT" ls-files | wc -l) 개 · $(du -sh "$OUT/.git" | cut -f1)"

# ---- 이어 붙는가: 올려 둔 것이 있으면 그 끝이 이번 것의 조상이어야 한다 ----
REMOTE=${DROBOT_NAV2_REMOTE:-https://github.com/protkjj/drobot_nav2.git}
if old=$(git ls-remote "$REMOTE" refs/heads/main 2>/dev/null | cut -f1) && [ -n "$old" ]; then
  if git -C "$OUT" merge-base --is-ancestor "$old" main 2>/dev/null; then
    echo "이어 붙는다: 올려 둔 main ($(echo "$old" | cut -c1-7)) 뒤로 $(git -C "$OUT" rev-list --count "$old..main") 커밋"
  else
    echo "이어 붙지 않는다: 올려 둔 main ($(echo "$old" | cut -c1-7)) 이 이번 것의 조상이 아니다 — 올리기 전에 까닭을 볼 것." >&2
  fi
else
  echo "올려 둔 main 을 읽지 못했다 (처음 올리는 것이거나 접근할 수 없다): $REMOTE"
fi
echo
echo "올리려면:"
echo "  git -C $OUT push $REMOTE main"
