#!/usr/bin/env bash
# Replay one recorded pi05_droid episode on the real robot: no model, no GPU,
# no images. A dataset replay server on the data host answers the exact pi0.5
# websocket protocol, so the proven direct-velocity chain (dry-run gate, return
# to start, velocity executor, gripper, watchdogs) is used unchanged.
#
#   ./run_remote_replay_task.sh TASK_ID show     只解析数据集/回合, 不动机械臂
#   ./run_remote_replay_task.sh TASK_ID verify   在数据机上离线校验动作流
#   ./run_remote_replay_task.sh TASK_ID status   回放服务与端口状态
#   ./run_remote_replay_task.sh TASK_ID          完整回放(手放急停)
#   ./run_remote_replay_task.sh TASK_ID stop     停回放服务并清理转发
set -euo pipefail
cd "$(dirname "${BASH_SOURCE[0]}")"
root_dir="$PWD"
if (( $# < 1 || $# > 2 )); then
  echo "Usage: $0 TASK_ID [run|home|reset|init|run-with-init|show|verify|status|stop]" >&2; exit 2
fi
task_id="$1"
mode="${2:-run}"
case "$mode" in
  run|home|reset|init|run-with-init|show|verify|status|stop) ;;
  *) echo "Usage: $0 TASK_ID [run|home|reset|init|run-with-init|show|verify|status|stop]" >&2; exit 2 ;;
esac

# --- 独立的初始化指令: 默认 run 不再做 homing/reset, 保证快速开始 -------
# init/home/reset 前彻底释放 FCI: 任何残留容器(含机器人栈、上一个 init 的容器)
# 都可能还连着机械臂 1337, 导致 "An FCI arm client is active". 这里全部清掉并
# 等机械臂真正释放会话, 必要时重试一次, 让 init 不再报这个错.
release_fci() {
  local ids
  ids="$(docker ps -q 2>/dev/null || true)"
  if [[ -n "$ids" ]]; then
    echo "停止残留容器以释放 FCI 会话..." >&2
    echo "$ids" | xargs -r docker rm -f >/dev/null 2>&1 || true
  fi
  for _ in $(seq 1 30); do
    ss -Htn state established dst 172.16.0.2:1337 >/dev/null 2>&1 || return 0
    sleep 0.5
  done
  echo "警告: 机械臂仍占用 FCI 会话; 若持续, 在 Desk 上重新使能 FCI" >&2
  return 0
}

fci_run() {
  release_fci
  "$@" || { release_fci; "$@"; }
}

if [[ "$mode" == home ]]; then
  echo "== 夹爪 homing + 张开 (不动机械臂) =="
  fci_run ./fci_init.sh --gripper-only
  exit $?
fi
if [[ "$mode" == reset ]]; then
  echo "== 机械臂回到保存位姿 =="
  fci_run ./scripts/fci_arm_reset.sh reset
  exit $?
fi
if [[ "$mode" == init ]]; then
  echo "== 夹爪 homing + 机械臂复位 =="
  fci_run ./fci_init.sh
  exit $?
fi

export VLA_SSH_KEY="${VLA_SSH_KEY:-/home/mac/.ssh/id_rsa_66}"
data_host="xmu@10.24.116.66"
data_ssh=(-n -o BatchMode=yes -o ConnectTimeout=10 -p 1172 -i "$VLA_SSH_KEY" "$data_host")
dataset_root="${REPLAY_DATASET_ROOT:-/mnt/82_store/vla/Franka_vr/cleaned_pi05_droid}"
replay_port_local="${REPLAY_CONNECT_PORT:-18096}"
replay_port_remote="${REPLAY_SERVER_PORT:-8096}"
server_src="$root_dir/server/replay_pi05_dataset_server.py"
server_dst="${REPLAY_SERVER_PATH:-/data/eainas/xmu/franka_eval/replay_pi05_dataset_server.py}"
python_bin="${REPLAY_PYTHON:-/data/vla/openpi-main/.venv/bin/python}"
tmux_session="${REPLAY_TMUX_SESSION:-pi05-replay-dataset}"

[[ -r "$server_src" ]] || { echo "缺少 $server_src" >&2; exit 2; }

# --- locate the dataset for this task -------------------------------------
# 数据集目录名与 registry task 编号错位的已知映射(默认值).
# 例: registry task1 "test tube rack in the black tray" 的目录叫 task2_rack_black_tray_fixed.
case "$task_id" in
  task1) default_dataset="$dataset_root/task2_rack_black_tray_fixed_pi05_droid" ;;
  *) default_dataset="" ;;
esac

if [[ -n "${REPLAY_DATASET:-}" ]]; then
  dataset_dir="$REPLAY_DATASET"
elif [[ -n "$default_dataset" ]]; then
  dataset_dir="$default_dataset"
  echo "内置映射: $task_id -> $(basename "$dataset_dir")" >&2
else
  mapfile -t candidates < <(ssh "${data_ssh[@]}" "ls -1d $dataset_root/${task_id}_* 2>/dev/null" || true)
  if (( ${#candidates[@]} == 0 )); then
    # 数据集目录名不跟 task 编号走 (registry task1 = task2_rack_black_tray_fixed),
    # 用指令关键词做一次匹配.
    instruction="$(python3 -c "import json,sys;d=json.load(open('vla_instruction_weights.json'));print(next((t['instruction'] for t in d['tasks'] if t['id']==sys.argv[1]),''))" "$task_id" 2>/dev/null || true)"
    matched_lines=""
    if [[ -n "$instruction" ]]; then
      echo "task $task_id 没有 ${task_id}_* 数据集, 按指令匹配: $instruction" >&2
      matched_lines="$(ssh "${data_ssh[@]}" "ls -1 $dataset_root" 2>/dev/null | python3 scripts/match_replay_dataset.py "$instruction" 2>/dev/null || true)"
    fi
    mapfile -t matched_arr < <(printf '%s\n' "$matched_lines" | sed '/^$/d')
    if (( ${#matched_arr[@]} == 0 )); then
      echo "找不到 $task_id 对应的数据集; 用 REPLAY_DATASET=<完整目录> 指定" >&2
      exit 2
    fi
    if [[ "${REPLAY_ALLOW_GUESS:-0}" != 1 ]]; then
      # 关键词匹配只是猜测: 回放错轨迹会真的撞到东西, 必须人工确认.
      echo "task $task_id 没有 ${task_id}_* 数据集; 按指令 \"$instruction\" 的候选:" >&2
      for name in "${matched_arr[@]}"; do
        echo "  REPLAY_DATASET=$dataset_root/$name ./run_remote_replay_task.sh $task_id" >&2
      done
      echo "(确认后可设 REPLAY_ALLOW_GUESS=1 让脚本自动选第一个)" >&2
      exit 2
    fi
    candidates=("$dataset_root/${matched_arr[0]}")
  fi
  # 优先选择非 *_train 的正式数据集
  dataset_dir="${candidates[0]}"
  for candidate in "${candidates[@]}"; do
    if [[ "$candidate" != *_train ]]; then dataset_dir="$candidate"; break; fi
  done
  (( ${#candidates[@]} > 1 )) && echo "注意: ${task_id} 匹配到 ${#candidates[@]} 个数据集, 使用 $dataset_dir" >&2
fi

mapfile -t episodes < <(ssh "${data_ssh[@]}" "ls -1 $dataset_dir/data/*/*.parquet 2>/dev/null | sort" || true)
if (( ${#episodes[@]} == 0 )); then
  echo "$dataset_dir 下没有 parquet 回合" >&2; exit 2
fi
episode_index="${REPLAY_EPISODE:-0}"
if (( episode_index < 0 || episode_index >= ${#episodes[@]} )); then
  echo "REPLAY_EPISODE=$episode_index 越界; 该数据集共 ${#episodes[@]} 条" >&2; exit 2
fi
episode_path="${episodes[$episode_index]}"

# 注意: 这里不能带 -n, 否则 stdin 被丢弃, 远端文件会被清空.
deploy_server() {
  base64 -w0 "$server_src" | ssh -o BatchMode=yes -o ConnectTimeout=10 -p 1172 -i "$VLA_SSH_KEY" "$data_host" "base64 -d > $server_dst"
}

# --- show / verify ---------------------------------------------------------
if [[ "$mode" == show || "$mode" == verify ]]; then
  echo "任务:   $task_id"
  echo "数据集: $dataset_dir"
  echo "回合:   $episode_index / $(( ${#episodes[@]} - 1 ))  ($(basename "$episode_path"))"
  echo "回放端: ws://127.0.0.1:$replay_port_local -> $data_host:$replay_port_remote"
  [[ "$mode" == show ]] && exit 0
  deploy_server
  echo "--- 离线动作流校验 ---"
  ssh "${data_ssh[@]}" "cd $dataset_dir && $python_bin $server_dst --verify --episode $episode_path"
  exit 0
fi

# --- status / stop ---------------------------------------------------------
if [[ "$mode" == status ]]; then
  if ssh "${data_ssh[@]}" "tmux has-session -t $tmux_session" 2>/dev/null; then
    echo "回放服务: 运行中 (tmux $tmux_session)"
  else
    echo "回放服务: 未运行"
  fi
  if ss -ltnpH "sport = :$replay_port_local" 2>/dev/null | grep -q .; then
    ss -ltnpH "sport = :$replay_port_local" | sed "s/^/本地 $replay_port_local: /"
  else
    echo "本地 $replay_port_local: 空闲"
  fi
  exit 0
fi

if [[ "$mode" == stop ]]; then
  ssh "${data_ssh[@]}" "tmux kill-session -t $tmux_session 2>/dev/null" || true
  for pid in $(ss -ltnpH "sport = :$replay_port_local" 2>/dev/null | sed -n "s/.*pid=\([0-9]\+\).*/\1/p"); do
    cmd="$(tr "\0" " " < "/proc/$pid/cmdline" 2>/dev/null || true)"
    [[ "$cmd" == *"-L 127.0.0.1:$replay_port_local:127.0.0.1:"* ]] && kill "$pid" 2>/dev/null || true
  done
  echo "回放服务已停, 端口 $replay_port_local 已清理"
  exit 0
fi

# --- run -------------------------------------------------------------------
# 回放不加载任何权重: 让 run_pi05_direct.sh 跳过模型服务的 probe/校验/停止,
# 只保留机器人栈 + adapter, 直接连数据集回放端.
export PI05_POLICY_EXTERNAL=1
# 回放日志写到 tmpfs: 执行器每个控制周期(10ms)都会同步 flush CSV, 落在外置
# USB 盘上会卡出数百毫秒, 直接触发 "invalid control period". 这只影响回放,
# 其它脚本仍用 /media/mac/Elements1|2, 行为不变.
export FRANKA_LOG_ROOT="${REPLAY_LOG_ROOT:-/dev/shm/franka_replay_logs}"
mkdir -p "$FRANKA_LOG_ROOT"
cleanup() {
  ssh -n -o BatchMode=yes -o ConnectTimeout=5 -p 1172 -i "$VLA_SSH_KEY" "$data_host" "tmux kill-session -t $tmux_session 2>/dev/null" || true
  local pid
  pid="$(ss -ltnpH "sport = :$replay_port_local" 2>/dev/null | sed -n "s/.*pid=\([0-9]\+\).*/\1/p" | head -n1)"
  [[ -n "$pid" ]] && kill "$pid" 2>/dev/null || true
}
trap cleanup EXIT

deploy_server
ssh "${data_ssh[@]}" "tmux kill-session -t $tmux_session 2>/dev/null" || true
ssh "${data_ssh[@]}" "tmux new-session -d -s $tmux_session \"cd $dataset_dir && $python_bin $server_dst --port $replay_port_remote --execute-horizon ${REPLAY_EXECUTE_HORIZON:-16} --checkpoint replay:$(basename "$episode_path") --episode $episode_path\""
for _ in $(seq 1 60); do
  ssh "${data_ssh[@]}" "ss -ltn | grep -q :$replay_port_remote" 2>/dev/null && break
  sleep 1
done
if [[ -n "$(ss -ltnpH "sport = :$replay_port_local" 2>/dev/null)" ]]; then
  echo "端口 $replay_port_local 已被占用; 先执行: $0 $task_id stop" >&2; exit 5
fi
ssh -fN -M -S "/tmp/replay_fwd_${replay_port_local}.ssh" -o ExitOnForwardFailure=yes -o BatchMode=yes -o ConnectTimeout=10 -p 1172 -i "$VLA_SSH_KEY" -L "127.0.0.1:$replay_port_local:127.0.0.1:$replay_port_remote" "$data_host"
echo "回放: $(basename "$dataset_dir") / $(basename "$episode_path")"
if [[ "$mode" == run-with-init ]]; then
  PI05_POLICY_CONNECT_HOST=127.0.0.1 PI05_POLICY_CONNECT_PORT="$replay_port_local" ./run_task_with_reset.sh "$task_id"
else
  # 纯回放, 最快启动: 不做 homing/复位, 直接跑. 夹爪开度 adapter 已容错,
  # 需要时单独执行 home / reset / init.
  PI05_POLICY_CONNECT_HOST=127.0.0.1 PI05_POLICY_CONNECT_PORT="$replay_port_local" ./run_task.sh "$task_id" run
fi
