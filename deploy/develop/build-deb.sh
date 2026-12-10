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
desktop=app/management/desktop/release/linux-unpacked
test -x "$desktop/robotending-manager"
test -f "$desktop/resources/app.asar"
cp -a "$desktop" "$stage/opt/robotending-manager"
# Keep Chromium's sandbox enabled on installed Ubuntu workstations.
chmod 4755 "$stage/opt/robotending-manager/chrome-sandbox"
integration=deploy/develop/desktop
install -Dm755 "$integration/launch" "$stage/usr/bin/robotending-manager"
install -Dm755 "$integration/configure-display" "$stage/usr/lib/robotending-manager/configure-display"
install -Dm755 "$integration/configure-database" "$stage/usr/lib/robotending-manager/configure-database"
install -Dm755 "$integration/session-control" "$stage/usr/lib/robotending-manager/session-control"
install -Dm644 "$integration/robotending-manager.service" "$stage/usr/lib/systemd/user/robotending-manager.service"
install -Dm644 "$integration/robotending-manager.desktop" "$stage/etc/xdg/autostart/robotending-manager.desktop"
install -Dm644 "$integration/robotending-manager.desktop" "$stage/usr/share/applications/robotending-manager.desktop"
install -Dm644 "$integration/60-robotending.conf" "$stage/usr/lib/systemd/sleep.conf.d/60-robotending.conf"
install -Dm644 "$integration/70-robotending-can.rules" "$stage/usr/lib/udev/rules.d/70-robotending-can.rules"
install -m755 "$integration/postinst" "$stage/DEBIAN/postinst"
install -m755 "$integration/prerm" "$stage/DEBIAN/prerm"
echo /etc/xdg/autostart/robotending-manager.desktop > "$stage/DEBIAN/conffiles"
# Workspace packages ship inside this deb. Resolve external runtime keys via rosdep.
colcon list --base-paths ros/src --names-only | LC_ALL=C sort -u > "$stage/local"
rosdep keys --rosdistro jazzy --from-paths ros/src --dependency-types=exec | LC_ALL=C sort -u > "$stage/keys"
LC_ALL=C comm -23 "$stage/keys" "$stage/local" > "$stage/external"
echo ros-jazzy-ros-base > "$stage/depends"
# Electron runtime and desktop integration dependencies on Ubuntu 24.04.
printf '%s\n' libasound2t64 libatk-bridge2.0-0t64 libatk1.0-0t64 libatspi2.0-0t64 \
    libc6 libcairo2 libcups2t64 libdbus-1-3 libdrm2 libexpat1 libgbm1 libglib2.0-0t64 \
    libgtk-3-0t64 libnspr4 libnss3 libpango-1.0-0 libx11-6 libxcb1 libxcomposite1 \
    libxdamage1 libxext6 libxfixes3 libxkbcommon0 libxrandr2 systemd libpam-systemd \
    dbus-user-session libglib2.0-bin dconf-gsettings-backend util-linux python3 mysql-server python3-pymysql >> "$stage/depends"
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
Description: RoboTending desktop and ROS 2 Jazzy station runtime for Ubuntu 24.04
CONTROL
# Ship the desktop and its lifecycle integration with the same signed runtime revision.
mkdir "$stage/package"
mv "$stage/opt" "$stage/usr" "$stage/etc" "$stage/DEBIAN" "$stage/package/"
dpkg-deb --root-owner-group --build "$stage/package" "$out/robotending-runtime_amd64.deb"
[[ $(stat -c %s "$out/robotending-runtime_amd64.deb") -le $((512 * 1024 * 1024)) ]]
