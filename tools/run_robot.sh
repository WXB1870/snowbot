#!/usr/bin/env bash
# One base terminal; select VR or replay in the upper terminal.
set -e

usage() {
    printf '%s\n' 'Usage: bash tools/run_robot.sh base [--no-impedance]' \
        '       bash tools/run_robot.sh vr|replay|menu|prepare [--home]' \
        '       bash tools/run_robot.sh check' \
        '       bash tools/run_robot.sh open-grippers' \
        '  base     Start servo, middle and topic upper; impedance is on by default.' \
        '  vr       Start VR, executor, browser and recording.' \
        '  check    Validate the selected VR configuration without starting nodes.' \
        '  replay   Start executor, Prepare, then the numbered menu (default).' \
        '  menu     Start executor and menu for an already mounted tool.' \
        '  prepare  Prepare only.' \
        '  open-grippers  Open both grippers, confirm measured stop, then exit; no arm takeover.' \
        '  --home   Smoothly zero arms and waist after powered hold, before the application.' \
        'Upper applications read the base mode automatically.'
}
mode="${1:-replay}"
if (( $# )); then shift; fi
case "$mode" in
    -h|--help) usage; exit 0 ;;
    base)
        if (( $# > 1 )) || [[ $# == 1 && "$1" != --no-impedance ]]; then usage >&2; exit 2; fi ;;
    vr|replay|menu|prepare|executor)
        if (( $# > 1 )) || [[ $# == 1 && "$1" != --home ]]; then usage >&2; exit 2; fi ;;
    check|open-grippers)
        if (( $# )); then usage >&2; exit 2; fi ;;
    *) usage >&2; exit 2 ;;
esac

root="$(cd -- "$(dirname -- "${BASH_SOURCE[0]}")/.." && pwd -P)"
# The deployment's selected machine profile supplies the domain in deploy.py.
export RMW_IMPLEMENTATION="${RMW_IMPLEMENTATION:-rmw_fastrtps_cpp}"
export FASTDDS_BUILTIN_TRANSPORTS="${FASTDDS_BUILTIN_TRANSPORTS:-UDPv4}"
source "$root/artifacts/robot/upper/env.sh"
if [[ -f "$root/artifacts/robot/fastdds-wired.xml" ]]; then
    export FASTRTPS_DEFAULT_PROFILES_FILE="$root/artifacts/robot/fastdds-wired.xml"
fi
if [[ "$mode" == check || "$mode" == open-grippers ]]; then
    exec python3 -u "$root/tools/deployment/deploy.py" "$mode"
fi
if [[ "$mode" == base ]]; then
    if [[ -f "$root/artifacts/robot/.ethercat-rx-trace-enabled" ]]; then
        export SNOWBOT_ECAT_RX_TRACE="${SNOWBOT_ECAT_RX_TRACE-1}"
    fi
    sudo -v
    exec python3 -u "$root/tools/deployment/deploy.py" services "$@"
fi
exec python3 -u "$root/tools/deployment/deploy.py" operator --frontend "$mode" "$@"
