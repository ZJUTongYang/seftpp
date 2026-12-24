---
venue: ICRA
year: 2023
repo: ZJUTongYang__seftpp
url: https://github.com/ZJUTongYang/seftpp
commit: 878ec83
paper: "Self-Entanglement-Free Tethered Path Planning for Non-Particle Differential-Driven Robot"
languages: C++
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/build_variants.sh, docker/bench.cpp, docker/run_demo.py, docker/check_path.py, docker/table1.csv, docker/run_icra.py
base_image: ubuntu:22.04
gpu_required: "no"
data: "bundled: the authors' 100 x 100 map, deleted at HEAD and taken from the git history"
demo: "Table I of the authors' extended paper (arXiv 2308.15931), 18 of 72 cells by default, all with --full, plus an independent geometric check of every path"
run_command: docker build -t osrr/zjutongyang__seftpp:demo . && docker run --rm osrr/zjutongyang__seftpp:demo
result: partial
result_detail: "Table I check counts reproduced exactly in 71 of 72 cells (the other differs by 40 in 251,896), total time ratio normal/improved 2.2 (paper 2.0); preset criterion FAIL: in all 72 cells the released code plans with a straight tether that crosses obstacles (static variables in map.cpp), and node counts of the two methods agree in only 42 of 72"
fixes: "CMakeLists.txt names a deleted file and omits sparsity.cpp; missing <cmath> in map.h; map restored from commit bd8bab4; Windows path replaced through a small harness; separate variant without static in the tether shortening"
image_size: 1.45 GB
build_minutes: 2
work_minutes: 118
date: "2026-12-23"
---

## Summary

The planner searches x, y, heading and tether homotopy class for a tethered differential-drive robot, keeping the tether inside an
admissible angle at the robot (SEF constraint) and under a maximum length (TLA). HEAD also has the authors' faster validity check.

After four small repairs the released code reproduces the check counts of Table I of the extended paper **exactly in 71 of 72 cells**.
It does so with a bug: the tether is modelled as a straight line from base to robot, through obstacles. So the published counts match a
planner that does not handle tether-obstacle contact. With the bug removed (one keyword, three lines) the tether bends
around the obstacles as in the paper's figures, but the counts and times are different. The two methods also differ slightly; the causes were found on a second computer (below). The preset criterion, which asked for valid paths, fails. Result: **partial**.

## Repository

- Paper match: certain. The README links the title above and calls it accepted; title, authors and code link agree with DOI 10.1109/ICRA48891.2023.10160549 (May 2023).
- The README names a second paper, "Sparse Waypoint Validity Checking for Self-Entanglement-Free Tethered Path Planning"
  (arXiv 2308.15931). HEAD (August 2023) is the code of that one; commit `bd8bab4` (September 2022) is the code of the ICRA submission.
- I had no access to the text of the ICRA paper (closed; ResearchGate answers 403), only to its abstract. **All paper numbers here are from the arXiv paper.**
- `cpp/src/main.cpp` has the three cases of the arXiv paper: tether to the back, right and left.

## Steps

1. **Data.** The commit "clean repo" (`74c5262`) deleted all maps. `original_map.bmp` is in the history and shows the 8 obstacles of Fig. 6.
2. **Criterion** (below) written before the first build. From reading, I already suspected the `static` variables, and wrote that down too.
3. **Build.** `CMakeLists.txt` lists the deleted `solver.cpp` and not `sparsity.cpp` (needed only when the improved method is switched on); `map.h` uses `cos`, `sin` and `floor` without `<cmath>`
   (`error: 'floor' was not declared in this scope`). Both are repaired in copies inside the image.
4. **Map path.** `main.cpp` opens `data_foldermap\original_map.bmp` and crashes without it (segmentation fault). With a file of
   exactly that name in the working directory, the authors' own `main()` runs and gives the same numbers as my harness.
5. **Harness** (mine, `docker/bench.cpp`): sets case, primitive length and resolution, then calls the authors' `planner_wrapper()`.
   The footprint is copied from `main.cpp`. The switch between the two methods is the authors' macro, so there are two builds.
6. **Checker** (mine, `docker/check_path.py`): tests each path for body collision, tether through obstacles, tether angle and length. It uses no planner function.
7. **Runs.** All 72 cells twice; the variant without `static` at resolution 1.0; the 2022 code with its own `main()`.

### Pass criterion (written before the first build)

Decided on HEAD as released. PASS only if all hold:

- C1: both methods find a path in all 72 cells, valid under the independent check.
- C2: both methods give the identical path and node count in all 72 cells (the paper's claim).
- C3: share of sparse checks within 2 percentage points of Table I in at least 65 of 72 cells.
- C4: dense and sparse counts within 10 % of Table I in at least 65 of 72 cells.
- C5: improved method faster in all 18 cells at resolution 0.1, with the time ratio within a factor 1.5 of the paper's.

## Result

| Criterion | Needed | Run 1 | Run 2 |
| --- | --- | --- | --- |
| C1 path found and valid | 72 | **0** | **0** |
| C2 same path and node count | 72 | **42** | **42** |
| C3 sparse share | 65 | 72 | 72 |
| C4 counts | 65 | 72 (71 exact) | 72 (71 exact) |
| C5 time ratio at resolution 0.1 | 18 | **16** | **16** |

```
case 1 length 6 res 1.0: dense/sparse 26571/92546 (77.69 %), paper 26571/92546 (77.69 %) EXACT; ...
[info] planner: as released; cells 72, finished 72; counts identical to Table I in 71
[info] paths found in 72; tether through an obstacle in 72; same path 66, same node count 42; improved faster in 67
[demo] RESULT: FAIL
```

Table I, examples (primitive length 6; time normal / improved in seconds; ours run 1, run 2):

| Case | Resolution | Counts dense / sparse, paper and ours | Time, paper | Time, ours |
| --- | --- | --- | --- | --- |
| 1 | 0.1 | 24049 / 80592, identical | 138.15 / 52.19 | 243.44 / 83.05, 203.35 / 57.71 |
| 2 | 0.1 | 8162 / 5059, identical | 18.17 / 12.49 | 31.28 / 21.01, 21.94 / 14.48 |
| 3 | 0.1 | 3878 / 10477, identical | 23.12 / 11.94 | 48.76 / 15.95, 28.37 / 13.74 |

- The one cell that is not exact is case 2, length 1, resolution 1.0: 251,856 sparse checks, paper 251,896, same percentage. A typing error in the paper? Not confirmed.
- **Time.** Sum over all cells, normal / improved: paper 1202 / 591 s (2.0x), ours 1721 / 781 s (2.2x) and 1606 / 713 s (2.3x). The
  improved method is faster in 64 and 67 of 72 cells (paper 70). The machine was shared (load 4 to 13 on 8 threads), so single times
  are not reliable. The cells that fail C5 differ between the two runs and all miss the factor 1.5 narrowly (1.57 to 1.60).

### The tether passes through obstacles

In `Map::straightenATwoSegmentCurve` (`cpp/src/map.cpp:340-342`) the triangle `tri_x`, `tri_y`, `tri` is declared `static`. C++ then sets
it only at the first call, so every later call tests the first triangle again and removes the middle point. The tether is always one
straight segment from base to robot. In all 72 cells the final path has states where this segment crosses an obstacle, and no path has a contact point.

Without `static` (`run_demo.py --fixed`, not the released code), resolution 1.0:

- Paths found in 17 of 18 cells, none with the tether through an obstacle, all with the tether length and angle respected, up to 4 contact points. Case 3 with length 1 finds no path.
- The plots of cases 1 and 3 look like Fig. 6 of the paper; those of the released code do not.
- Counts are 0.3 to 10 times those of Table I. The share of sparse checks is higher in case 2 (59 against 42 % at length 6). The improved method is faster in 17 of 18 cells, 1.15x in total. In a second run, all counts and checks were the same, but it was faster in only 15 of 18, so this small gain is within the timing noise of the shared machine.

### Other observations

- **The two methods are not fully equivalent in the code.** The paper says the improved check does not change the number of nodes or the path. Node counts
  differ in 30 of 72 cells: none in case 1, 10 in case 2 (at most 0.02 %), 20 in case 3 (up to 22 %); the path differs in 6 cells of case 3. This also
  happens without `static`. The causes are in the section "Why the two methods differ".
- **The body clips obstacles** in 24 of 24 paths of case 1 and 15 of 24 of case 3 (improved method), none in case 2. The planner tests only sampled
  outline points. The loop at `main.cpp:209` leaves out the edge from the last corner to the first one. The first one is the anchor of the tether, so this opening
  is probably intended (the tether leaves the body there); the side effect is that the last corner is not tested, a real corner of the body in cases 1 and 3.
- **The 2022 code** (`docker/run_icra.py`, own `main()`) has a different tether routine that does bend the tether. It solves all 15 tasks, and 12
  paths pass my check. The others have 5 poses with a body clip under 0.25 grid and 1 state with the tether through an obstacle; 3 states with a wrong angle; and 3 poses with a body clip.
  There are no paper numbers to compare. In this version footprints accumulate over the robots of a run (`map.cpp:707` never clears), which may explain part of it.

## Second computer (2026-12-23)

Image built again from the branch; runs with 2 CPUs on a shared machine.

- Default demo (18 cells) and `--full` (72 cells): the same counts as before, 71 of 72 identical to Table I, and the same cell differs. Same path in 66 cells, same node
  count in 42, tether through an obstacle in 72. Time 779 / 389 s (2.0x), improved method faster in 60 of 72 cells; C5 holds in 17 of 18.
  Other tests ran at the same time, so the times are only indicative.
- `--fixed`: paths in 17 of 18 cells (not case 3, length 1), none through an obstacle, tether length and angle respected, up to 4 contact points; 1.13x faster in total, faster in 15 of 18 cells.
- `run_icra.py` (2022 code): the same as before, 15 tasks solved and 12 paths valid, with the same defects in the other three.
- **Tether, single test.** Map with one square block and a tether pulled around it: the released `deformTether()` returns a straight line through the block
  when another call came before (as the first call it ends with a segmentation fault, probably endless recursion); without `static` it returns the contact point at the corner, (60, 40), with or without an earlier call.
  Contact is intended: Fig. 6 of the paper shows tethers bent at obstacle corners. The 2022 code fills its triangle (`tri_vertx`, `tri_verty`) again in every call.
- **Checker, single test.** Eight hand-made cases (tether through, around, along and 0.2 inside a block; wrong angle; body in and out of the block) all give the expected answer.
- **Build, single tests.** As cloned, CMake stops at the missing `solver.cpp`. Without `<cmath>`, GCC 11 stops at `map.h`. Without `sparsity.cpp`, only the improved method fails to link.

### Why the two methods differ

Four places. Tests on copies, not part of the image; the search was not changed except by the first.

1. **Heading of straight motions.** `generateMotion` calls `theta_list.resize(n, theta)` on a `static` vector, which changes nothing after the first call. A straight
   motion keeps the headings of the motion computed just before (steering angle -0.1), so the robot moves in a straight line and turns, by up to 0.2 rad at length 6.
   The paper assumes a constant heading there. `assign(n, theta)` corrects it. It also changes the search, so the counts are then not those of Table I.
2. **Maximum of the cosine.** `max_cos_value_in_interval` (`sparsity.cpp:5`) tests pi/2 where the cosine has its maximum at 0: for (-1, 1) it returns 0.54, not 1.
3. **A sign in the angle condition for F-L and B-R.** Eq. 83 of the paper goes from `y0 + R sin(theta0 + pi/2)` to `y0 - R cos(theta0)`; it should be `+`
   (at t = 0 the result is not y0). So B in Eq. 97 and in `sparsity.cpp:93` and `:117` should be `o_y - y_0 - R cos(theta_0)`. Checked on the page image.
4. **Direction of the arcs with negative steering.** `generateMotion` increases the heading for `dir = 1` with both signs of steering. With negative steering, `dir = 1`
   is then a backward motion, but `isSEFGuaranteed` treats it as forward (F-R), so the intervals of F-R and B-L are exchanged.

The conditions for the tether length (`isTLAGuaranteed`) have similar errors, which matter only when the tether is near its maximum length.
Its `sin` in B (`:213`, `:260`) follows Eq. 132 of the paper; Eq. 46 has `cos`, which is right.

Test 1, 400,000 random arcs made by the authors' `generateMotion`, each sampled at 401 points. The tether angle is not monotonic in 6,888 of them, and the released condition
declares 6,414 of these "guaranteed"; with 2 to 4 corrected, 0. For the tether length: 49,871 of 64,391 with the released condition, 0 with a condition derived again from the geometry.

Test 2, node counts of the normal and the improved method (resolution 1.0, 18 cells):

| Change | Tether as released | Tether without `static` |
| --- | --- | --- |
| none | same in 9 | same in 6 |
| 2 to 4 | 13 | 7 |
| 1 to 4 | **18** | 12 |
| 1 to 4 and the length condition | **18** | **18** |

In the last row the path is also the same in all cells, the improved method is faster in 16 and 18 of 18.
With changes 1 to 4 and the tether as released, the two methods also agree at the other three resolutions (54 of 54 cells, same nodes and same result; in 3 of them
neither finds a path).

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/ZJUTongYang__seftpp.git   # full history, no --depth
cd ZJUTongYang__seftpp
docker build -t osrr/zjutongyang__seftpp:demo .
docker run --rm osrr/zjutongyang__seftpp:demo                                          # resolution 1.0, about 3 min
docker run --rm osrr/zjutongyang__seftpp:demo python3 docker/run_demo.py --full        # 72 cells, about 40 min
docker run --rm osrr/zjutongyang__seftpp:demo python3 docker/run_demo.py --fixed       # without static, about 4 min
docker run --rm osrr/zjutongyang__seftpp:demo python3 docker/run_icra.py               # 2022 code, about 3 min
```

The default demo prints `[demo] RESULT: FAIL` by design: the criterion was not changed after the first run.

## Limitations / notes

- The comparison is with the extended arXiv paper, not with the ICRA text.
- Two runs per cell (paper: average of 20). Counts and paths are identical in both runs. Times are CPU times of the authors' own timer.
- Not done: cases 4 and 5 (planner without the SEF constraint, not in the repository) and the real-robot tests.
- The variant without `static` was run at resolution 1.0 only. The corrected conditions were tested on copies and are not part of the image.
- The body check uses the full 4 x 2 outline sampled every 0.1 grid, stricter than the planner's own test.
- CPU only. Containers limited to 2 or 2.5 CPUs. No upstream file was edited.
