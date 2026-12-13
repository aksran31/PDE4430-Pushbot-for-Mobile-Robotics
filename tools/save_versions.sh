#!/usr/bin/env bash
# save_versions.sh - record every Webslinger version in git: one commit + one tag per version.
#
#   cd ~/ros2_ws/src/PDE4430-Pushbot-for-Mobile-Robotics
#   cp tools/save_versions.sh /tmp/ && bash /tmp/save_versions.sh /mnt/c/Users/aksra/Downloads
#   git push origin main --tags
# (run a COPY: the script replaces the tools/ folder while it works)
#
# Then any version can be looked at again with   git checkout v2-lite   (and back with   git checkout main).
#
# How: for each version, the package folders are emptied and that version's zip is unpacked, so each commit
# holds exactly that version (no files left over from a newer one).  Your own README.md and .gitignore are
# not touched.  v1 is the tall robot you saved on the branch backup/tall-webslinger: it only gets a tag.
set -euo pipefail

DL="${1:?usage: bash tools/save_versions.sh <folder with the zips, e.g. /mnt/c/Users/aksra/Downloads>}"
DIRS="bay_pusher test tools launch config urdf docs images maps"

newest() {   # newest file matching a pattern (Windows saves repeats as "name (1).zip")
    ls -t "$DL"/$1 2>/dev/null | head -1
}

if [ -n "$(git status --porcelain)" ]; then
    echo "You have uncommitted changes. Commit them first (git add -A && git commit -m '...'), then run me again."
    exit 1
fi

# v1: the tall robot on its backup branch
V1=""
for ref in backup/tall-webslinger origin/backup/tall-webslinger; do
    if git rev-parse --verify -q "$ref" >/dev/null; then V1="$ref"; break; fi
done
if [ -n "$V1" ]; then
    git tag -f -a v1-tall-webslinger "$V1" -m "v1: tall robot, flat drop gate (kept for the record)"
    echo "tagged v1-tall-webslinger  <- $V1"
else
    echo "no branch backup/tall-webslinger here - skipping the v1 tag"
fi

save() {   # save <tag> <message> <zip pattern> [second zip pattern to unpack on top]
    local tag="$1" msg="$2" z1 z2
    z1="$(newest "$3")"
    if [ -z "$z1" ]; then echo "!! $3 not found in $DL - skipping $tag"; return; fi
    git rm -r -q --ignore-unmatch $DIRS
    rm -rf $DIRS
    unzip -q -o "$z1"
    if [ -n "${4:-}" ]; then
        z2="$(newest "$4")"
        if [ -z "$z2" ]; then echo "!! $4 not found - skipping $tag"; git reset -q --hard HEAD; return; fi
        unzip -q -o "$z2"
    fi
    find . -name '*Zone.Identifier' -delete
    git add -A
    git commit -q -m "$msg" || echo "($tag: nothing new to commit - tagging the current commit)"
    git tag -f -a "$tag" -m "$msg"
    echo "saved $tag  <- $(basename "$z1")${4:+ + $(basename "$z2")}"
}

save v2-lite             "Webslinger Lite: low single boom; big sphere pushed in the V, small ones caged" \
     'webslinger_lite_v1*.zip'
save v2.1-lite-autopilot "Lite + camera perception, fetch autopilot, SLAM mapping launch" \
     'webslinger_lite_v1*.zip' 'webslinger_lite_v2*.zip'
save v3-web-net          "v3: tall boom + V-shaped web net cages all three; autopilot fetch + deliver + all" \
     'webslinger_v3*.zip'
save v4                  "v4: SLAM pose, anchored bay, cargo check + re-fetch, look-out search, home/bay, faster" \
     'webslinger_v4*.zip'
save v5                  "v5: pull-in cage, LiDAR bay detection + release check, IMU tilt guard" \
     'webslinger_v5*.zip'

echo
git log --oneline --decorate -n 8
echo
echo "Now publish them:   git push origin main --tags"
