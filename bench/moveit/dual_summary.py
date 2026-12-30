"""Summarizes the two-arm benchmark (see README.md, "Two arms").

python3 dual_summary.py RESULTS.json [RESULTS.json ...]

For each planner's results, validated by dual_bench.py: how many queries
it planned, how many of those paths are free in MoveIt's mesh model, how
many have the two arms touching, the planning time (median, 90th
percentile, largest, over all queries) and the median joint-space length
of the paths (14 joints, Euclidean, summed along the path's samples).
"""
import json
import math
import statistics
import sys

for path in sys.argv[1:]:
    rs = json.load(open(path))["results"]
    ok = [r for r in rs if r["success"]]
    t = sorted(r["time_s"] * 1e3 for r in rs)
    length = [sum(math.dist(a, b) for a, b in zip(r["waypoints"], r["waypoints"][1:])) for r in ok]
    print(f"{path}: planned {len(ok)}/{len(rs)}, free {sum(r.get('mesh_free', False) for r in ok)}, "
          f"arms touching {sum(r.get('arms_touch', False) for r in ok)}; "
          f"{statistics.median(t):.1f} ms median, {t[math.ceil(0.9 * len(t)) - 1]:.1f} ms p90, {t[-1]:.1f} ms max; "
          f"length {statistics.median(length):.2f} rad median")
