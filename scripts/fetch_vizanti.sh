#!/bin/bash
# Fetches Vizanti (the iPad UI, issue #33) at the commit pinned in workspace.repos
# into src/vizanti, applies patches/vizanti.patch, and leaves the demos out of the
# build. Safe to run again; stops rather than touch other local changes.
set -e
cd "$(dirname "${BASH_SOURCE[0]}")/.."
root="$PWD"
patch="$root/patches/vizanti.patch"
read -r url version < <(awk '/^  [^ ]/{on=($1=="vizanti:")} on&&$1=="url:"{u=$2} on&&$1=="version:"{v=$2} END{print u, v}' workspace.repos)
[ -d src/vizanti/.git ] || git clone "$url" src/vizanti
cd src/vizanti
# Undo the patch, this version or an earlier committed one. Anything else that
# is changed here is someone's work, and stops the script below.
old=$(mktemp); trap 'rm -f "$old"' EXIT
undone=
for rev in WORKTREE $(git -C "$root" log --format=%H -- patches/vizanti.patch); do
    if [ "$rev" = WORKTREE ]; then cp "$patch" "$old"
    else git -C "$root" show "$rev:patches/vizanti.patch" > "$old" 2>/dev/null || continue; fi
    if git apply -R --check "$old" 2>/dev/null; then git apply -R "$old"; undone=1; break; fi
done
if [ -n "$(git status --porcelain --untracked-files=no)" ]; then
    [ -z "$undone" ] || git apply "$old"   # put the patch back
    echo "src/vizanti has other local changes; not touching it." >&2
    exit 1
fi
git cat-file -e "$version^{commit}" 2>/dev/null || git fetch origin
git checkout -q --detach "$version"
git apply "$patch"
touch vizanti_demos/COLCON_IGNORE vizanti/COLCON_IGNORE
echo "src/vizanti is at $version, patched."
