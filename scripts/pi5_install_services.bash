#!/usr/bin/env bash
# Install Kenny's sensor-only systemd services on the Pi.
#   sudo bash scripts/pi5_install_services.bash [--enable] [--user NAME]
# Installs kenny-sensors and kenny-web-debugger. There is intentionally no
# service for pi5_nav2_drive.py, Collision Monitor or Nav2: motor control must
# be started by a person standing at the physical cutoff.
set -euo pipefail

repo=$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)
user=${SUDO_USER:-}
enable=0
autonomous=0
while (( $# )); do
    case "$1" in
        --enable) enable=1; shift ;;
        --autonomous) autonomous=1; shift ;;
        --user) user=${2:?--user needs a name}; shift 2 ;;
        *) printf 'Usage: sudo bash %s [--autonomous] [--enable] [--user NAME]\n' "$0" >&2; exit 2 ;;
    esac
done
if (( EUID != 0 )); then
    printf 'Run with sudo.\n' >&2; exit 1
fi
if [[ -z $user || $user == root ]] || ! id -u -- "$user" >/dev/null 2>&1; then
    printf 'Name the unprivileged robot account with --user (e.g. kenny).\n' >&2; exit 2
fi
if [[ $repo == *[@\|]* ]]; then
    printf 'Repository path contains an unsupported character: %s\n' "$repo" >&2; exit 2
fi

if [[ ! -e /etc/default/kenny ]]; then
    install -m 0644 "$repo/configs/systemd/kenny.env" /etc/default/kenny
    printf 'Created /etc/default/kenny; verify KENNY_LIDAR_PATH.\n'
else
    printf 'Keeping existing /etc/default/kenny.\n'
fi
if (( autonomous )); then
    units=(kenny-autonomous.service kenny-render-sync.service)
else
    units=(kenny-sensors.service kenny-web-debugger.service)
fi
for unit in "${units[@]}"; do
    sed -e "s|@REPO@|$repo|g" -e "s|@USER@|$user|g" \
        "$repo/configs/systemd/$unit" > "/etc/systemd/system/$unit"
    chmod 0644 "/etc/systemd/system/$unit"
done
systemctl daemon-reload
if (( enable )); then
    systemctl enable --now "${units[@]}"
    systemctl --no-pager status "${units[@]}" || true
else
    printf 'Installed. Start now:   sudo systemctl start %s\n' "${units[*]}"
    printf 'Start on every boot:    sudo systemctl enable %s\n' "${units[*]}"
fi
