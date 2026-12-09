#!/usr/bin/env bash
set -euo pipefail
cd -- "$(dirname -- "${BASH_SOURCE[0]}")"
[[ $(id -u) == 0 && $(dpkg --print-architecture) == amd64 ]] || {
    echo "Install the system timer as root on an Ubuntu 24.04 amd64 station." >&2
    exit 1
}
install -Dm644 update.py /usr/local/lib/robotending-deploy/update.py
install -Dm644 signing-key.pem /usr/local/lib/robotending-deploy/signing-key.pem
install -Dm644 robotending-develop.service /etc/systemd/system/robotending-develop.service
install -Dm644 robotending-develop.timer /etc/systemd/system/robotending-develop.timer
systemctl daemon-reload
systemctl enable --now robotending-develop.timer
