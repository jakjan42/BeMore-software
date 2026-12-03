#!/usr/bin/env bash
set -euo pipefail

if [[ $EUID -ne 0 ]]; then
    echo "Run as root: sudo $0" >&2
    exit 1
fi

SRC="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"

command -v make >/dev/null && command -v gcc >/dev/null || {
    echo "Need gcc and make (e.g. apt install build-essential / dnf install gcc make)" >&2
    exit 1
}

echo "==> Building"
make -C "$SRC" clean bemored

echo "==> Creating system user 'bemored'"
id -u bemored &>/dev/null || \
    useradd --system --no-create-home --shell /usr/sbin/nologin bemored

echo "==> Installing files"
install -d -m 755 /opt/bemored /etc/bemored
# Stop first so the running binary can be replaced (ignore if not installed yet)
systemctl stop bemored.service 2>/dev/null || true
install -m 755 "$SRC/bemored" /opt/bemored/bemored
# Don't overwrite an existing config
[[ -f /etc/bemored/bemored.conf ]] || \
    install -m 644 "$SRC/bemored.conf" /etc/bemored/bemored.conf
install -m 644 "$SRC/bemored.service" /etc/systemd/system/bemored.service

echo "==> Enabling and starting service"
systemctl daemon-reload
systemctl enable --now bemored.service

echo
systemctl --no-pager status bemored.service || true
cat << MSG

Done. Edit /etc/bemored/bemored.conf to set the file to watch, then:
  sudo systemctl restart bemored
Logs:  journalctl -u bemored -f
MSG
