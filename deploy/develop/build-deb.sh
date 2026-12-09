#!/usr/bin/env bash
# Run in the CI Jazzy container after building the merged /opt/robotending overlay.
set -eo pipefail
: "${GITHUB_SHA:?}" "${GITHUB_RUN_NUMBER:?}" "${RUNNER_TEMP:?}"
[[ $GITHUB_SHA =~ ^[0-9a-f]{40}$ && $GITHUB_RUN_NUMBER =~ ^[0-9]+$ ]]
[[ $(dpkg --print-architecture) == amd64 ]]
prefix=/opt/robotending
out="$RUNNER_TEMP/packages"
stage=$(mktemp -d)
trap 'rm -r -- "$stage"' EXIT
mkdir -p "$stage/opt" "$stage/DEBIAN" "$out"
cp -a "$prefix" "$stage/opt/"
# Workspace packages ship inside this deb. Resolve external runtime keys via rosdep.
colcon list --base-paths ros/src --names-only | LC_ALL=C sort -u > "$stage/local"
rosdep keys --rosdistro jazzy --from-paths ros/src --dependency-types=exec | LC_ALL=C sort -u > "$stage/keys"
LC_ALL=C comm -23 "$stage/keys" "$stage/local" > "$stage/external"
echo ros-jazzy-ros-base > "$stage/depends"
while IFS= read -r key; do
    resolved=$(rosdep resolve --rosdistro jazzy "$key")
    [[ ${resolved%%$'\n'*} == '#apt' ]] || { echo "Expected an APT dependency for $key" >&2; exit 1; }
    tail -n +2 <<< "$resolved" | tr ' ' '\n' >> "$stage/depends"
done < "$stage/external"
depends=$(sed '/^$/d' "$stage/depends" | LC_ALL=C sort -u | paste -sd, -)
cat > "$stage/DEBIAN/control" <<CONTROL
Package: robotending-runtime
Version: 0~develop.${GITHUB_RUN_NUMBER}+g${GITHUB_SHA:0:12}
Architecture: amd64
Maintainer: ArcAmberTeam <support@users.noreply.github.com>
Depends: $depends
X-Robotending-Commit: $GITHUB_SHA
Description: RoboTending ROS 2 Jazzy station runtime for Ubuntu 24.04
CONTROL
# Only the installed overlay belongs in the package, alongside Debian control data.
mkdir "$stage/package"
mv "$stage/opt" "$stage/DEBIAN" "$stage/package/"
dpkg-deb --root-owner-group --build "$stage/package" "$out/robotending-runtime_amd64.deb"
