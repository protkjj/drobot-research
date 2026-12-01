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
#   그다음 새 저장소에 내놓지 않을 것을 이력 전체에서 지운다 (2026-12-02 에 정한 것).
#     - 커밋의 작성자 · 커미터 메일: 사람마다 GitHub 의 noreply 주소로 바꾼다 (아래 NOREPLY 표, 이름으로 찾는다).
#       GitHub 이 그 커밋을 그 계정의 것으로 그대로 보여 준다. 표에 없는 이름이 나오면 멈춘다 — 표에 더할 것.
#     - 파일 내용 속의 메일 주소 (예전 package.xml · setup.py 의 관리자 메일): removed@example.invalid 로 바꾼다.
#       noreply 주소는 그대로 둔다.
#     - 커밋 메시지의 'Co-Authored-By: Claude ...' 줄과 'Claude-Session: ...' 줄.
#   이 저장소의 이력은 건드리지 않는다. 지우는 것은 내보낸 복제본에서만이다.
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

# 둘째 걸음 — 작아진 복제본에서 메일 주소와 Claude 표기를 지운다.
# (파일 내용을 바꾸려면 모든 파일을 읽어야 한다. 첫 걸음과 한 번에 하면 이 저장소의 2.9 GB 를 다 읽는다.)
RULES=$(mktemp)
trap 'rm -f "$RULES"' EXIT
echo 'regex:[A-Za-z0-9._%+-]+@(?!users\.noreply\.github\.com)[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}==>removed@example.invalid' > "$RULES"
"$FILTER_REPO" --force --quiet --replace-text "$RULES" --commit-callback '
import re
NOREPLY = {
    b"protkjj":    b"233691867+protkjj@users.noreply.github.com",
    b"kangjun":    b"233691867+protkjj@users.noreply.github.com",
    b"essong2220": b"245366495+essong2220@users.noreply.github.com",
    b"hwkwon0501": b"39251423+hwkwon0501@users.noreply.github.com",
}
def noreply(name, email):
    if email.endswith(b"@users.noreply.github.com") or email == b"noreply@github.com":
        return email
    if name not in NOREPLY:
        raise SystemExit("export_plugin_repo: no noreply address for the commit identity %r - add it to NOREPLY" % name)
    return NOREPLY[name]
commit.author_email = noreply(commit.author_name, commit.author_email)
commit.committer_email = noreply(commit.committer_name, commit.committer_email)
kept = [line for line in commit.message.split(b"\n")
        if not re.match(rb"(?i)\s*(co-authored-by:\s*claude\b|claude-session:)", line)]
message = b"\n".join(kept).rstrip() + b"\n"
commit.message = re.sub(rb"[A-Za-z0-9._%+-]+@(?!users\.noreply\.github\.com)[A-Za-z0-9-]+(?:\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}",
                        b"removed@example.invalid", message)
'
cd "$REPO"
git -C "$OUT" branch -q -m main

# ---- 확인: 지우기로 한 것이 남지 않았나 (커밋의 메일 · 파일 내용 · 커밋 메시지, 이력 전체) ----
EMAIL='[A-Za-z0-9._%+-]+@[A-Za-z0-9-]+(\.[A-Za-z0-9-]+)*\.[A-Za-z]{2,}'
ALLOWED='@users\.noreply\.github\.com$|^noreply@github\.com$|^removed@example\.invalid$'
leftover() {   # 표준 입력의 줄들 가운데 허용한 주소가 아닌 것의 가짓수
  { grep -v -E "$ALLOWED" || true; } | sort -u | wc -l
}
n=$(git -C "$OUT" log --format='%ae%n%ce' main | leftover)
[ "$n" = 0 ] || { echo "커밋의 작성자 · 커미터에 noreply 가 아닌 메일이 $n 가지 남았다 — 올리지 말 것." >&2; exit 1; }
n=$(git -C "$OUT" rev-list main | while read -r c; do git -C "$OUT" grep -I -h -o -E "$EMAIL" "$c" -- . || true; done | leftover)
[ "$n" = 0 ] || { echo "파일 내용에 메일 주소가 $n 가지 남았다 — 올리지 말 것." >&2; exit 1; }
n=$(git -C "$OUT" log --format='%B' main | { grep -o -E "$EMAIL" || true; } | leftover)
[ "$n" = 0 ] || { echo "커밋 메시지에 메일 주소가 $n 가지 남았다 — 올리지 말 것." >&2; exit 1; }
n=$(git -C "$OUT" log --format='%B' main | { grep -c -i -E '^[[:space:]]*(co-authored-by:[[:space:]]*claude|claude-session:)' || true; })
[ "$n" = 0 ] || { echo "커밋 메시지에 Claude 공동 작성자 줄이 $n 줄 남았다 — 올리지 말 것." >&2; exit 1; }
# 줄 머리의 표기는 위에서 지웠다. 본문에서 Claude 를 말하는 커밋이 있으면 알려 준다 — 그런 메시지는 내보내는 경로
# (네 패키지 · release/drobot_nav2/)를 건드리는 커밋에 쓰지 말 것. 이미 올린 커밋이면 고칠 수 없으니 여기서 본다.
said=$(git -C "$OUT" log --format='%h %s' -i -E --grep='claude|anthropic' main || true)
if [ -n "$said" ]; then
  echo "커밋 메시지 본문에 Claude · Anthropic 이 나오는 커밋이 있다 — 올리지 말 것:" >&2; echo "$said" >&2; exit 1
fi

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
