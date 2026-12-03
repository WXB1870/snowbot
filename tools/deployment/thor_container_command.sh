#!/usr/bin/env bash
# Install under the short command names in Thor's Docker environment.
set -e

command_name=${0##*/}
case "$command_name" in
    home) set -- vr --home "$@" ;;
    open-gripper) set -- open-grippers "$@" ;;
    vr|replay|menu|prepare|check) set -- "$command_name" "$@" ;;
    *) printf '未知的 Snowbot 操作：%s\n' "$command_name" >&2; exit 2 ;;
esac

# One upper session at a time, even if the operator opens multiple terminals.
exec 9>>/workspace/bindu/log/vr/.thor-operator.lock
if ! flock -n 9; then
    printf '%s\n' '已有 Snowbot 上层会话，请先在原终端正常退出。' >&2
    exit 75
fi
exec bash /workspace/snowbot/tools/run_robot.sh "$@"
