#!/usr/bin/env python3
"""Serve one converted pi05_droid episode over the pi0.5 policy-server protocol.

Drop-in replacement for serve_policy.py on a spare port: the pi05 direct adapter
connects exactly as it does to the model, but every response is the next 16-step
action chunk taken verbatim from a LeRobot episode parquet. No model, GPU, or
images are used, so the recorded action trajectory is replayed as-is.

  --verify  load the episode, validate the chunk stream, print stats, exit.
            Never opens a socket, never touches the robot.
"""
from __future__ import annotations

import argparse
import json
from pathlib import Path
from typing import Any, Dict, List

import msgpack
import numpy as np

ACTION_SHAPE = (16, 8)


def _pack(obj: Any) -> Any:
    # The adapter's _unpack only recognises this exact marker set.
    if isinstance(obj, np.ndarray):
        return {
            b"__ndarray__": True,
            b"data": obj.tobytes(),
            b"dtype": str(obj.dtype),
            b"shape": obj.shape,
        }
    if isinstance(obj, np.generic):
        return obj.item()
    raise TypeError(f"cannot serialize {type(obj)}")


def _unpack(obj: Dict[bytes, Any]) -> Any:
    if obj.get(b"__ndarray__") and b"data" in obj and b"dtype" in obj and b"shape" in obj:
        return np.ndarray(buffer=obj[b"data"], dtype=np.dtype(obj[b"dtype"]), shape=obj[b"shape"])
    return obj


def PACK(value: Any) -> bytes:
    return msgpack.packb(value, default=_pack, use_bin_type=True)


def UNPACK(value: bytes) -> Any:
    return msgpack.unpackb(value, object_hook=_unpack, raw=False)


def load_episode(path: Path) -> np.ndarray:
    import pyarrow.parquet as pq

    names = pq.read_schema(path).names
    column_name = "actions" if "actions" in names else "action"
    table = pq.read_table(path, columns=[column_name])
    column = table.column(column_name).to_pylist()
    actions = np.asarray([np.asarray(row, dtype=np.float64) for row in column])
    if actions.ndim != 2 or actions.shape[1] != ACTION_SHAPE[1]:
        raise SystemExit(f"{path}: action shape {actions.shape}, expected (*, {ACTION_SHAPE[1]})")
    if not np.isfinite(actions).all():
        raise SystemExit(f"{path}: action contains NaN/Inf")
    return actions


class EpisodeReplay:
    """Serves consecutive 16-step chunks; after the end it holds the final pose."""

    def __init__(self, actions: np.ndarray, execute_horizon: int) -> None:
        self.actions = actions
        self.horizon = execute_horizon
        self.cursor = 0

    def next_chunk(self) -> np.ndarray:
        start = self.cursor
        self.cursor += self.horizon
        segment = self.actions[start:start + ACTION_SHAPE[0]]
        chunk = np.zeros((ACTION_SHAPE[0], ACTION_SHAPE[1]), dtype=np.float64)
        if len(segment) == 0:
            chunk[:, 7] = float(self.actions[-1, 7])
            return chunk
        chunk[:len(segment)] = segment
        chunk[len(segment):] = segment[-1]
        return chunk

    def done(self) -> bool:
        return self.cursor >= len(self.actions)


def build_stream(actions: np.ndarray, horizon: int) -> List[np.ndarray]:
    replay = EpisodeReplay(actions, horizon)
    stream: List[np.ndarray] = []
    while not replay.done():
        stream.append(replay.next_chunk())
    return stream


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--episode", required=True, type=Path)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--port", type=int, default=8096)
    parser.add_argument("--execute-horizon", type=int, default=ACTION_SHAPE[0])
    parser.add_argument("--checkpoint", default="", help="declared label only, never loaded")
    parser.add_argument("--verify", action="store_true")
    args = parser.parse_args()

    actions = load_episode(args.episode)
    stream = build_stream(actions, args.execute_horizon)
    if args.verify:
        speeds = np.linalg.norm(actions[:, :7], axis=1)
        grip = actions[:, 7]
        print(json.dumps({
            "episode": str(args.episode),
            "frames": int(len(actions)),
            "chunks": len(stream),
            "execute_horizon": args.execute_horizon,
            "chunk_shape": list(stream[0].shape) if stream else None,
            "joint_speed_max": round(float(speeds.max()), 4),
            "joint_speed_p99": round(float(np.percentile(speeds, 99)), 4),
            "gripper_min": round(float(grip.min()), 4),
            "gripper_max": round(float(grip.max()), 4),
            "gripper_transitions": int(np.count_nonzero(np.diff(grip > 0.5))),
        }, indent=2))
        return

    from websockets.sync.server import serve

    state = EpisodeReplay(actions, args.execute_horizon)
    metadata = {
        "policy_name": "pi0.5-DROID replay (pi05_droid dataset)",
        "action_dim": ACTION_SHAPE[1],
        "action_shape": list(ACTION_SHAPE),
        "replay": True,
        "checkpoint": args.checkpoint,
        "episode": str(args.episode),
    }

    def handler(ws, _path=None) -> None:
        ws.send(PACK(metadata))
        while True:
            try:
                payload = ws.recv(timeout=120)
            except Exception:
                return
            if payload is None:
                return
            ws.send(PACK({"actions": state.next_chunk()}))

    print(f"replay ws://{args.host}:{args.port} episode={args.episode.name} frames={len(actions)}",
          flush=True)
    with serve(handler, args.host, args.port, max_size=None) as server:
        server.serve_forever()


if __name__ == "__main__":
    main()
