#!/bin/bash
# Fetches Vizanti (the iPad UI, issue #33) at the commit pinned in workspace.repos
# into src/vizanti, applies patches/vizanti.patch, and leaves the demos out of the
# build. Safe to run again; stops rather than touch other local changes.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
patch="$PWD/patches/vizanti.patch"
read -r url version < <(awk '/^  [^ ]/{on=($1=="vizanti:")} on&&$1=="url:"{u=$2} on&&$1=="version:"{v=$2} END{print u, v}' workspace.repos)
[ -d src/vizanti/.git ] || git clone "$url" src/vizanti
cd src/vizanti
# Back to the pinned commit only if the patch is the only change here.
git apply -R --check "$patch" 2>/dev/null && git apply -R "$patch"
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    echo "src/vizanti has other local changes; not touching it." >&2
    exit 1
fi
git cat-file -e "$version^{commit}" 2>/dev/null || git fetch origin
git checkout -q --detach "$version"
git apply "$patch"
touch vizanti_demos/COLCON_IGNORE vizanti/COLCON_IGNORE
echo "src/vizanti is at $version, patched."
