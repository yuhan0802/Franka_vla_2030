#!/usr/bin/env bash
set -euo pipefail
cd /home/mac/franka_vr_docker
[[ $# -ge 1 && $# -le 2 ]] || { echo "Usage: $0 TASK_ID [show]"; exit 2; }
task_id="$1"
mode="${2:-run}"
case "$mode" in run|show) ;; *) exit 2;; esac
export VLA_SSH_KEY="${VLA_SSH_KEY:-/home/mac/.ssh/id_rsa_66}"
export FRANKA_LOG_ROOT="${FRANKA_LOG_ROOT:-/media/mac/Elements2/franka_vr_docker/logs}"
export PI05_SERVER_GPU="${PI05_SERVER_GPU:-5}" VLA_SERVER_PORT="${VLA_SERVER_PORT:-8094}"
export PI05_REMOTE_ENV_FILE="${PI05_REMOTE_ENV_FILE:-/dev/shm/pi05-xmu/env.sh}"
export PI05_REMOTE_LOG_ROOT="${PI05_REMOTE_LOG_ROOT:-/dev/shm/pi05-xmu/logs}"
export PI05_REMOTE_TMUX_TMPDIR="${PI05_REMOTE_TMUX_TMPDIR:-/dev/shm/pi05-xmu/tmux}"
export PI05_DIRECT_PREDICTION_HORIZON="${PI05_DIRECT_PREDICTION_HORIZON:-16}"
export PI05_DIRECT_EXECUTE_HORIZON="${PI05_DIRECT_EXECUTE_HORIZON:-16}"
session_dir=$(mktemp -d)
cleanup() {
  if [[ -S "$session_dir/ssh" ]]; then ssh -S "$session_dir/ssh" -O exit xmu@10.24.116.66 2>/dev/null || true; fi
  rm -f -- "$session_dir/registry.json"
  rmdir -- "$session_dir" || true
}
trap cleanup EXIT
ssh_args=(-o BatchMode=yes -o ConnectTimeout=10 -p 1172 -i "$VLA_SSH_KEY" xmu@10.24.116.66)
ssh "${ssh_args[@]}" "cat /data/eainas/xmu/franka_eval/vla_instruction_weights.json" > "$session_dir/registry.json"
export VLA_TASK_CONFIG="$session_dir/registry.json"
./run_task.sh "$task_id" show
[[ "$mode" == run ]] || exit 0
mountpoint -q /media/mac/Elements2
ssh "${ssh_args[@]}" "test -r '$PI05_REMOTE_ENV_FILE'"
ssh -fN -M -S "$session_dir/ssh" -o ExitOnForwardFailure=yes -L "127.0.0.1:18094:127.0.0.1:$VLA_SERVER_PORT" "${ssh_args[@]}"
PI05_POLICY_CONNECT_HOST=127.0.0.1 PI05_POLICY_CONNECT_PORT=18094 ./run_task_with_reset.sh "$task_id"
