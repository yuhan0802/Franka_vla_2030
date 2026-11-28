#!/usr/bin/env python3
"""Rank cleaned_pi05_droid datasets against a task instruction.

Dataset names do not follow registry task ids (registry task1 "Place the test
tube rack in the black tray" is task2_rack_black_tray_fixed_pi05_droid), so rank
by keyword overlap with inverse document frequency, ignoring *_train mirrors.

usage: ls -1 DATASET_ROOT | match_replay_dataset.py "<instruction>"
prints up to 3 candidate names, best first.
"""
import re
import sys
from collections import Counter

STOP = {
    "the", "a", "an", "in", "into", "on", "onto", "and", "or", "to", "of", "its", "it",
    "from", "with", "place", "put", "pick", "up", "down", "then", "please", "position",
    "initial", "storage", "fixed", "new", "v2", "droid", "pi05", "clean", "take",
}


def tokens(text):
    return [w for w in re.findall(r"[a-z0-9]+", text.lower()) if len(w) > 2 and w not in STOP]


def main():
    if len(sys.argv) != 2:
        sys.exit("usage: match_replay_dataset.py <instruction> < candidate-names")
    words = tokens(sys.argv[1])
    names = [line.strip() for line in sys.stdin if line.strip()]
    pool = [n for n in names if not n.endswith("_train")] or names
    freq = Counter()
    for name in pool:
        low = name.lower()
        for word in set(w for w in words if w in low):
            freq[word] += 1
    scored = []
    for name in pool:
        low = name.lower()
        score = sum(1.0 / freq[w] for w in set(words) if w in low)
        scored.append((score, -len(name), name))
    scored.sort(reverse=True)
    if not scored or scored[0][0] == 0:
        sys.exit(1)
    for _, _, name in scored[:3]:
        print(name)


if __name__ == "__main__":
    main()
