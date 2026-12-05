#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
install -Dm644 update.py "$HOME/.local/lib/robotending-deploy/update.py"
install -Dm644 robotending-develop.service "$HOME/.config/systemd/user/robotending-develop.service"
install -Dm644 robotending-develop.timer "$HOME/.config/systemd/user/robotending-develop.timer"
systemctl --user daemon-reload
systemctl --user enable --now robotending-develop.timer
systemctl --user start robotending-develop.service
