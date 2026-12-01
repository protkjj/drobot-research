#!/bin/bash
# World Collection 을 정해 둔 커밋으로 받아, 월드 열세 개를 높이맵으로 바꾼다 —
# 단일 과제 월드(SC) 열 개 전부와, 그 밖에 처음에 시험해 본 셋(F1 미로 s08 둘 · RP2 창고).
# 컨테이너 밖, 저장소 루트에서 돌린다. 받은 것과 만든 높이맵은 dumps/world_collection/ 에 둔다 (git 이 무시하는 폴더).
#
#   benchmark/world_collection/fetch.sh
#   WC_SRC=<이미 받아 둔 저장소> benchmark/world_collection/fetch.sh    # 다시 받지 않는다 (커밋은 확인한다)
#
# 원본: https://github.com/mertgulerx/world-collection (Apache-2.0, Mert Güler). 이 저장소에는 원본 파일을 올리지 않는다.
# 받은 파일은 읽기만 한다 — 그 안의 코드는 실행하지 않고, 변환기는 이 폴더의 것을 python3 -I 로 돌린다.
set -euo pipefail
HERE=$(cd "$(dirname "$0")" && pwd)
REPO=$(cd "$HERE/../.." && pwd)
URL=https://github.com/mertgulerx/world-collection.git
COMMIT=b9702a92a601a3dbb3bf899d89476e5840181c43      # 2026-11-21
DEST=$REPO/dumps/world_collection
SRC=${WC_SRC:-$DEST/upstream}
# 원본 폴더 이름[:높이맵 이름]. 이름을 안 적으면 wc_<월드 ID 소문자>
WORLDS="SC1_square_loop SC2a_narrow_passage_1m2 SC2b_narrow_passage_2m0 SC3_dead_end_comb SC4_office_strip
        SC5_nested_pockets SC6_open_hall SC7a_clutter_field_low SC7b_clutter_field_high SC8_zigzag
        F1_maze_s08_perfect_kr:wc_maze_perfect F1_maze_s08_braid50_kr:wc_maze_braid50 RP2_industrial_warehouse"

if [ ! -d "$SRC/.git" ]; then
  # 필요한 파일만 받는다 (월드의 SDF 와 world.yaml). 저장소 전체는 렌더 그림 때문에 200 MB 가 넘는다.
  mkdir -p "$(dirname "$SRC")"
  git clone --quiet --filter=blob:none --no-checkout "$URL" "$SRC"
fi
if [ -z "${WC_SRC:-}" ]; then
  git -C "$SRC" sparse-checkout set --no-cone '/worlds/SC*/*.sdf' '/worlds/SC*/world.yaml' \
      '/worlds/F1_maze_s08_*_kr/*.sdf' '/worlds/F1_maze_s08_*_kr/world.yaml' \
      '/worlds/RP2_*/*.sdf' '/worlds/RP2_*/world.yaml' '/worlds/RP2_*/NOTICE' /LICENSE /CITATION.cff
  git -C "$SRC" checkout --quiet "$COMMIT"
fi
HEAD=$(git -C "$SRC" rev-parse HEAD)
[ "$HEAD" = "$COMMIT" ] || { echo "받은 저장소의 커밋이 다르다: $HEAD (기대 $COMMIT)" >&2; exit 1; }

mkdir -p "$DEST/maps"
for item in $WORLDS; do
  w=${item%%:*}; name=${item#*:}; [ "$name" = "$item" ] && name=""
  python3 -I "$HERE/wc_to_heightmap.py" "$SRC/worlds/$w" "$DEST/maps" $name
done
echo "높이맵: ${DEST#"$REPO"/}/maps  (원본 커밋 ${COMMIT:0:7})"
