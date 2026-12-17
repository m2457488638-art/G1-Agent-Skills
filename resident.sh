#!/usr/bin/env bash
set -euo pipefail
cd "$(dirname "$(realpath "$0")")"
export XDG_RUNTIME_DIR="${XDG_RUNTIME_DIR:-/run/user/$(id -u)}"
unit=unitree-redblock-sim.service
if systemctl --user is-active --quiet "$unit"; then
    echo "Reusing $unit"
else
    opts=()
    for key in DISPLAY XAUTHORITY PROJECT_ROOT ISAAC_PYTHON; do
        if [[ -n "${!key:-}" ]]; then opts+=("--setenv=$key"); fi
    done
    systemd-run --user --collect --unit="$unit" --working-directory="$PWD" \
        "${opts[@]}" "$PWD/start.sh" --resident --gui --place "$@"
fi
for i in {1..480}; do
    pid=$(systemctl --user show "$unit" -p MainPID --value)
    if [[ "$pid" != 0 && -f runs/current && "$(cut -d' ' -f1 runs/current)" == "$pid" ]]; then
        session=$(cut -d' ' -f2 runs/current)
        echo "SESSION $session"
        exec python3 scripts/client.py "$session" status
    fi
    systemctl --user is-active --quiet "$unit" || break
    sleep 1
done
echo "Check journalctl --user -u $unit -n 30" >&2
exit 1
