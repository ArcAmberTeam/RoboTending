#!/usr/bin/env bash
set -euo pipefail
station_dir="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")" && pwd -P)"
export ROBOTENDING_LEGACY_WORKSPACE="${ROBOTENDING_LEGACY_WORKSPACE:-$station_dir}"
if [[ -n "${RT_MANAGER_EXECUTABLE:-}" ]]; then
    exec "$RT_MANAGER_EXECUTABLE" "$@"
fi
if [[ -x /usr/bin/robotending-manager ]]; then
    exec /usr/bin/robotending-manager "$@"
fi
desktop_dir="$station_dir/../app/management/desktop"
if [[ ! -f "$desktop_dir/out/main/index.js" || ! -x "$desktop_dir/node_modules/.bin/electron" ]]; then
    printf 'Build the Electron manager first: cd "%s" && npm ci && npm run build\n' "$desktop_dir" >&2
    exit 1
fi
cd -- "$desktop_dir"
exec ./node_modules/.bin/electron . "$@"
