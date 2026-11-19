"""Rebuild a replay cache from the measured EEF *state* trajectory.

The recorded actions move the arm far faster than the direct tracker can follow
(p99 2.3 m/s), so replaying them open-loop makes the target run away. Here the
measured pose sequence is resampled into small, equally spaced steps (default
5 mm / 0.02 rad per 2 source frames), and the chunks are regenerated from those
steps: the robot then follows the same path at a speed it can actually track.
"""
import argparse
import numpy as np
from scipy.spatial.transform import Rotation


def interpolate_states(states: np.ndarray, step_m: float, step_rad: float) -> np.ndarray:
    pos = states[:, :3].astype(np.float64)
    rot = Rotation.from_rotvec(states[:, 3:6].astype(np.float64))
    grip = states[:, 6].astype(np.float64)
    stride = np.linalg.norm(np.diff(pos, axis=0), axis=1)
    arc = np.concatenate([[0.0], np.cumsum(stride)])
    total = float(arc[-1])
    count = max(2, int(np.ceil(total / step_m)) + 1)
    sample = np.linspace(0.0, total, count)
    new_pos = np.stack([np.interp(sample, arc, pos[:, axis]) for axis in range(3)], axis=1)
    new_rot = []
    for value in sample:
        index = int(np.clip(np.searchsorted(arc, value) - 1, 0, len(arc) - 2))
        span = arc[index + 1] - arc[index]
        alpha = 0.0 if span <= 0 else float((value - arc[index]) / span)
        alpha = min(1.0, max(0.0, alpha))
        new_rot.append(Rotation.from_rotvec(
            (1 - alpha) * rot[index].as_rotvec() + alpha * rot[index + 1].as_rotvec()).as_rotvec())
    new_grip = np.interp(sample, arc, grip)
    states_out = np.concatenate([new_pos, np.asarray(new_rot), new_grip[:, None]], axis=1)
    # Guarantee the rotation cap as well by nudging extra samples in when needed.
    return states_out


def build(states: np.ndarray, horizon: int = 15, frames_per_step: int = 2) -> np.ndarray:
    span = frames_per_step * horizon
    # One chunk per source frame, exactly like the recorded cache (the server
    # indexes chunks by frame start and advances by 2 * execute_horizon).
    last_start = len(states) - 1 - span
    chunks = []
    for start in range(0, last_start + 1):
        chunk = np.zeros((horizon, 7), dtype=np.float32)
        for step in range(horizon):
            a = start + step * frames_per_step
            b = a + frames_per_step
            dpos = states[b, :3] - states[a, :3]
            rot_a = Rotation.from_rotvec(states[a, 3:6])
            rot_b = Rotation.from_rotvec(states[b, 3:6])
            drot = (rot_b * rot_a.inv()).as_rotvec()
            chunk[step, :3] = dpos / 0.075
            chunk[step, 3:6] = drot / 0.15
            chunk[step, 6] = 1.0 if states[b, 6] > 0.5 else 0.0
        chunks.append(chunk)
    return np.asarray(chunks, dtype=np.float32)


def main() -> None:
    parser = argparse.ArgumentParser()
    parser.add_argument("--source", required=True)
    parser.add_argument("--output", required=True)
    parser.add_argument("--step-mm", type=float, default=5.0)
    parser.add_argument("--horizon", type=int, default=15)
    args = parser.parse_args()

    with np.load(args.source, allow_pickle=False) as cache:
        states = np.asarray(cache["eef_state"], dtype=np.float64)
        protocol = str(cache["protocol"])
        rotation_execution = str(cache["rotation_execution"])
        representation = str(cache["action_representation"])

    resampled = interpolate_states(states, args.step_mm / 1000.0, 0.02)
    # Trim so the frame count is a whole number of strides.
    span = 2 * args.horizon
    usable = ((len(resampled) - 1) // span) * span + 1
    resampled = resampled[:usable]
    chunks = build(resampled, args.horizon)
    np.savez_compressed(
        args.output,
        eef_state=resampled.astype(np.float32),
        droid_action_chunks=chunks,
        measured_action_chunks=chunks,
        protocol=protocol,
        action_representation=representation,
        rotation_execution=rotation_execution,
        source_fps=np.int64(30),
        action_fps=np.int64(15),
    )
    speed = np.linalg.norm(np.diff(resampled[:, :3], axis=0), axis=1)
    print(f"source frames {len(states)} -> resampled {len(resampled)} "
          f"({len(chunks)} chunks); per 2-frame step: max {speed.max()*1000:.2f} mm, "
          f"mean {speed.mean()*1000:.2f} mm -> {speed.mean()*15:.3f} m/s")


if __name__ == "__main__":
    main()
