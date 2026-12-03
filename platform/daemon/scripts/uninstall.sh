#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run as root: sudo $0" >&2
    exit 1
fi

systemctl disable --now bemored.service 2>/dev/null || true
rm -f /etc/systemd/system/bemored.service
systemctl daemon-reload
rm -rf /opt/bemored
echo "Removed service and /opt/bemored."
echo "Left in place (delete manually if wanted): /etc/bemored, user 'bemored'"
