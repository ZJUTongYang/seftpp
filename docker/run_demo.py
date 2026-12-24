"""Table I of arXiv 2308.15931 with the released planner, compared cell by cell (replication code).

Prints one line per cell and "[demo] RESULT: PASS|FAIL" against the criterion fixed before the first run.
"""
import argparse
import csv
import hashlib
import os
import pathlib
import re
import subprocess
import sys
import tempfile

from check_path import check

HERE = pathlib.Path(__file__).resolve().parent
WORK = pathlib.Path("/opt/work")
MAP = WORK / "original_map.bmp"


def run(variant, case, length, resolution, out, timeout):
    path_file = out / f"path_{variant}_{case}_{length}_{resolution}.csv"
    cmd = [str(WORK / "bin" / f"bench_{variant}"), str(MAP), str(case), str(length), resolution, str(path_file)]
    try:
        text = subprocess.run(cmd, check=True, capture_output=True, text=True, timeout=timeout).stdout
    except subprocess.TimeoutExpired:
        return None
    line = [s for s in text.splitlines() if s.startswith("BENCH")][-1]
    res = {k: float(v) for k, v in re.findall(r"(\w+)=(-?[\d.]+)", line)}
    geometry, valid = check(path_file, case, MAP)
    res.update(geometry, valid=valid, md5=hashlib.md5(path_file.read_bytes(), usedforsecurity=False).hexdigest())
    return res


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--resolutions", nargs="+", default=["1.0"], choices=["1.0", "0.7", "0.4", "0.1"])
    ap.add_argument("--full", action="store_true", help="all four resolutions, the 72 cells of Table I")
    ap.add_argument("--fixed", action="store_true", help="planner without the `static` triangle (not the released code)")
    ap.add_argument("--timeout", type=float, default=600)
    ap.add_argument("--out", default=os.environ.get("OUT_DIR"))
    args = ap.parse_args()
    sys.stdout.reconfigure(line_buffering=True)
    out = pathlib.Path(args.out or tempfile.mkdtemp(prefix="seftpp_"))
    prefix = "fixed_" if args.fixed else ""
    resolutions = ["1.0", "0.7", "0.4", "0.1"] if args.full else args.resolutions
    with open(HERE / "table1.csv", newline="") as f:
        table = [r for r in csv.DictReader(f) if r["resolution"] in resolutions]

    rows = []
    for t in table:
        case, length, resolution = int(t["case"]), int(t["length"]), t["resolution"]
        pair = [run(prefix + v, case, length, resolution, out, args.timeout) for v in ("normal", "improved")]
        if None in pair:
            print(f"case {case} length {length} res {resolution}: timeout after {args.timeout:.0f} s")
            rows.append(dict(case=case, length=length, resolution=resolution, timeout=1))
            continue
        a, b = pair
        dense, sparse = int(b["dense"]), int(b["sparse"])
        percent = 100 * sparse / max(1, dense + sparse)
        p_dense, p_sparse = int(t["dense"]), int(t["sparse"])
        row = dict(
            case=case, length=length, resolution=resolution, timeout=0,
            found=int(a["found"] and b["found"]), valid=int(a["valid"] and b["valid"]),
            same_nodes=int(a["nodes"] == b["nodes"]), same_path=int(a["md5"] == b["md5"]),
            nodes_normal=int(a["nodes"]), nodes_improved=int(b["nodes"]),
            length_normal=a["length"], length_improved=b["length"],
            dense=dense, sparse=sparse, paper_dense=p_dense, paper_sparse=p_sparse,
            exact=int(dense == p_dense and sparse == p_sparse),
            percent=round(percent, 2), paper_percent=float(t["percent"]),
            time_normal=a["time"], time_improved=b["time"],
            ratio=round(a["time"] / b["time"], 3),
            paper_ratio=round(float(t["time_normal"]) / float(t["time_improved"]), 3),
            body_hits=b["body_hits"], body_deep=b["body_deep"], tether_hits=b["tether_hits"], phi_bad=b["phi_bad"],
            path_nodes=b["nodes_path"], contacts=b["contacts"], longest_tether=round(b["longest"], 3))
        rows.append(row)
        print(f"case {case} length {length} res {resolution}: dense/sparse {dense}/{sparse} ({percent:.2f} %), "
              f"paper {p_dense}/{p_sparse} ({t['percent']} %){' EXACT' if row['exact'] else ''}; "
              f"time {a['time']:.2f}/{b['time']:.2f} s, paper {t['time_normal']}/{t['time_improved']}; "
              f"nodes {row['nodes_normal']}/{row['nodes_improved']}; path {'same' if row['same_path'] else 'DIFFERS'}, "
              f"{'valid' if row['valid'] else 'INVALID'} (tether through obstacle at {row['tether_hits']} of "
              f"{row['path_nodes']} nodes, body clips at {row['body_hits']} poses, {row['body_deep']} deeper than 0.25)")

    fields = max(rows, key=len).keys()
    with open(out / "results.csv", "w", newline="") as f:
        writer = csv.DictWriter(f, fields)
        writer.writeheader()
        writer.writerows(rows)

    done = [r for r in rows if not r["timeout"]]
    n = len(rows)
    need = -(-65 * n // 72)
    fine = [r for r in done if r["resolution"] == "0.1"]

    def count(test):
        return sum(bool(test(r)) for r in done)

    def near(ours, paper):
        return abs(ours - paper) <= 0.1 * paper

    c1 = count(lambda r: r["found"] and r["valid"])
    c2 = count(lambda r: r["same_nodes"] and r["same_path"])
    c3 = count(lambda r: abs(r["percent"] - r["paper_percent"]) <= 2)
    c4 = count(lambda r: near(r["dense"], r["paper_dense"]) and near(r["sparse"], r["paper_sparse"]))
    c5 = sum(r["ratio"] > 1 and 1 / 1.5 <= r["ratio"] / r["paper_ratio"] <= 1.5 for r in fine)
    print(f"[info] planner: {'without static (not the released code)' if args.fixed else 'as released'}; "
          f"cells {n}, finished {len(done)}; counts identical to Table I in {count(lambda r: r['exact'])}")
    print(f"[info] paths found in {count(lambda r: r['found'])}; tether through an obstacle in "
          f"{count(lambda r: r['tether_hits'])}; same path {count(lambda r: r['same_path'])}, "
          f"same node count {count(lambda r: r['same_nodes'])}; improved faster in {count(lambda r: r['ratio'] > 1)}")
    checks = [("C1 path found and valid", c1, n), ("C2 normal and improved identical", c2, n),
              ("C3 sparse share within 2 points", c3, need), ("C4 counts within 10 %", c4, need)]
    if fine:
        checks.append(("C5 faster, ratio within 1.5x (res 0.1)", c5, sum(r["resolution"] == "0.1" for r in rows)))
    for name, got, needed in checks:
        print(f"[check] {name}: {got} (needed {needed}): {'yes' if got >= needed else 'NO'}")
    print(f"[demo] RESULT: {'PASS' if all(g >= k for _, g, k in checks) else 'FAIL'}")


if __name__ == "__main__":
    main()
