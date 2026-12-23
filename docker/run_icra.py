"""Runs the September 2022 version of the code (commit bd8bab4, the ICRA 2023 submission) and checks its paths.

Upstream main() is used unchanged: input 1 runs case_left (3 robots, one task), input 2 case_right (4 tasks x 3 robots).
"""
import csv
import pathlib
import shutil
import subprocess
import tempfile

import numpy as np

from check_path import check_states, outline

SRC = pathlib.Path("/opt/work/icra/cpp")
MAP = SRC / "map" / "original_map.bmp"
BACK = [(-1, 0), (-2, -1), (2, -1), (2, 1), (-2, 1)]
R1 = [(0, 0), (1, -1), (2, -1), (2, 1), (-2, 1), (-2, -1), (-1, -1)]
R2 = [(0, 0), (1.5, -1), (-2, -1), (2, -1), (2, 1), (-2, 1), (-1, -1)]
R3 = [(0, 0), (1.5, -1), (-2, -1), (2, -1), (2, 1), (-2, 1), (-1.5, -1)]
L1 = [(0, 0), (0.5, 1), (-2, 1), (-2, -1), (2, -1), (2, 1), (1.8, 1)]


def read_states(path_file):
    states = []
    with open(path_file, newline="") as f:
        for row in csv.reader(f):
            v = [float(x) for x in row]
            n = 5 + 2 * int(v[3])
            states.append((v[0], v[1], v[2], np.array(v[5:n]).reshape(-1, 2), np.array(v[n:]).reshape(-1, 3)))
    return states


def main():
    work = pathlib.Path(tempfile.mkdtemp(prefix="icra_"))
    shutil.copytree(SRC / "map", work / "map")
    good = total = 0
    for choice, name, robots in ((1, "left", [BACK, R1, L1]), (2, "right", [R1, R2, R3])):
        cwd = work / name
        cwd.mkdir()
        done = subprocess.run([str(SRC / "build" / "seftpp_main")], cwd=cwd, input=f"{choice}\n", encoding="latin-1",
                              capture_output=True, check=False, timeout=1800)
        print(f"case_{name}: exit code {done.returncode}")
        summary = cwd / ("cpp_planner_path_config_left.csv" if choice == 1 else "cpp_planner_path_config.csv")
        with open(summary, newline="") as f:
            for row in csv.DictReader(f):
                i, j = int(row["case_count"]) - 1, int(row["phi_count"]) - 1
                files = sorted(cwd.glob(f"cpp_planner_path*_{i}_{j}.csv"))
                pts = [(float(row[k + "_point_x"]), float(row[k + "_point_y"])) for k in ("base", "start", "goal")]
                res, valid = check_states(read_states(files[0]), robots[j], outline(1 if robots[j] is BACK else 2), MAP, *pts)
                total += 1
                good += valid
                print(f"  task {i} robot {j}: phi [{float(row['phi1']):.2f}, {float(row['phi2']):.2f}], "
                      f"length {float(row['path_length']):.2f}, {float(row['run_time']):.2f} s, "
                      f"nodes {row['node_expand']}, {'valid' if valid else 'INVALID'} {res}")
    print(f"[icra] {good} of {total} paths pass the independent check")


if __name__ == "__main__":
    main()
