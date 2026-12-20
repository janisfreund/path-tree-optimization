---
venue: IROS
year: 2024
repo: janisfreund__path-tree-optimization
url: https://github.com/janisfreund/path-tree-optimization
commit: 160e5cd
paper: Camera-Based Belief Space Planning in Discrete Partially-Observable Domains
languages: C++, Python
ros: none
upstream_docker: none
replication_files: Dockerfile, docker/run_demo.py, docker/patch_pyplusplus.py
base_image: ubuntu:20.04
gpu_required: "no"
data: "none (scenarios are PyBullet models from the authors' companion repo thesis-pybullet, cloned at 8e4f64a, 324 MB)"
demo: "Headless version of the authors' benchmarks.py: PTO in the door environment, default vs camera-based state sampler, 12 seeds each, success and path-tree cost every 50 iterations up to 1000"
run_command: docker build -t osrr/janisfreund__path-tree-optimization:demo . && docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void osrr/janisfreund__path-tree-optimization:demo
result: partial
result_detail: "Door env, 12 seeds, 1000 PTO iterations (~80-90 s each): camera sampler 11/12 solved, mean cost 11.70; default sampler 7/12, mean cost 12.63; pre-set criterion (camera 12/12) FAIL; paper Fig. 7 runs to 1200 s (camera 100 % at ~500 s, default ~800 s), not reached here"
fixes: Py++ 1.8.5 'File name too long' on Partial's Boost.Graph types (shortened value-traits/class file names with a hash); webapp/ needed by CMake install_python; OMPL_REGISTRATION=OFF; numpy pinned 1.23.5 for SciPy; PyBullet DIRECT mode (TinyRenderer camera) instead of GUI; models path and sample_data written to a temp work dir
image_size: 3.91 GB
build_minutes: 13
work_minutes: 115
date: "2026-12-20"
---

## Summary

The repository is a fork of OMPL.app 1.5.2 that adds the PTO (path tree optimization)
belief-space planner (`ompl::geometric::Partial`), a world model with partially
observable objects, and Python binding changes. The paper's experiments live in the
authors' second repository `janisfreund/thesis-pybullet` (PyBullet scenes, a camera
observation model and the camera-based state sampler, `scripts/benchmarks.py`).

The Docker image builds libompl, the Python modules util/base/geometric of this fork
(Py++ generation needed a fix for over-long file names) and the thesis C++ demos,
clones thesis-pybullet at its last commit (8e4f64a, same day as this repo's commit), and runs a headless copy of
`benchmarks.py` on the door environment (paper Sec. VI-A, Fig. 7a): 12 seeds with the
default sampler and 12 with the camera-based sampler, 0-1000 iterations, checkpoint
every 50 (the settings in `benchmarks.py`).

Result: the planner runs and finds path trees; with 1000 iterations (about 80-90 s of
planning per run on 3 CPUs) the camera-based sampler solved 11/12 runs and the default
sampler 7/12, with lower mean cost for the camera sampler (11.70 vs 12.63). The
criterion fixed before running (camera 12/12 by the last checkpoint) failed by one
seed. The paper's Fig. 7 is plotted against planning time up to 1200 s, while the
repository's benchmark script uses iterations; at a comparable budget (about 90 s)
the paper's door curves are also well below 100 %, so the numbers cannot be compared
one to one. Result: partial.

## Repository

- `ompl/src/ompl/geometric/planners/partial/src/Partial.cpp` (1292 lines): PTO;
  benchmark mode records the path-tree cost at checkpoints (`Partial.cpp:58-63`,
  `:265-268`, `:336`).
- `ompl/src/ompl/base/World.h`, `src/World.cpp`: world states and beliefs.
- `ompl/py-bindings/generate_bindings.py`: exposes `TargetCheckerFn`, the
  world API and the planner to Python.
- `demos/Thesis/*.cpp`: C++ toy problems (random observation callbacks).
- Companion repo `thesis-pybullet` (commit 8e4f64a, 2023-03-02, same day as this
  repo's only commit 160e5cd): `pb_ompl.py` (OMPL interface, Python validity checker,
  `target_found` renders a 224x224 camera image and detects coloured objects),
  `scripts/environments.py` (door, search and rescue, warehouse, parking...),
  `scripts/camera_state_sampler.py`, `scripts/benchmarks.py` (GUI, writes CSVs).
- The README names no paper; it was identified by the GitHub link in footnote 1 of
  the IROS 2024 paper (DOI 10.1109/IROS58592.2024.10802363, PDF at
  argmin.lis.tu-berlin.de/papers/24-freund-IROS.pdf).

## Steps

1. Read README (install via `install-ompl-ubuntu.sh --python`, `make update_bindings`,
   `make`), the planner sources and thesis-pybullet. Paper PDF downloaded and
   converted with `pdftotext`. Paper setup: Ubuntu 20.04, PyBullet
   3.2.5, OMPL 1.5, 12 runs per sampler (Sec. VI).
2. Target and pass criterion, written before the first run: door environment
   (Sec. VI-A, Fig. 7a), default vs camera-based sampler, 12 runs (seeds 1-12) each,
   benchmark mode 0-1000 iterations, checkpoint every 50 (as in `benchmarks.py`).
   Paper text: camera sampler 100 % success "after around 500 seconds", default
   "around 800 seconds". PASS if (a) the camera sampler solves 12/12 by the last
   checkpoint and (b) it reaches 100 % no later than the default sampler.
   When writing it I read the paper's numbers as iteration counts (the x-axis of
   `benchmarks.py`); looking at Fig. 7 during the first full run (before any result
   was printed) showed its x-axis is time [s] up to 1200 s. The criterion was kept
   unchanged.
3. Dockerfile on `ubuntu:20.04`: apt Boost/Eigen/assimp/fcl/castxml; pip
   `pygccxml==2.2.1 pyplusplus==1.8.5` (OMPL 1.5 era), `pybullet==3.2.5`,
   OpenCV headless, SciPy, Matplotlib, progressbar2. Build with `make -j3`,
   containers with `--cpus=3`. `-DOMPL_REGISTRATION=OFF` (no browser call).
4. Build 1: CMake error `file failed to open for reading: /opt/pto/webapp/omplweb.py`
   (top-level `install_python` reads it) -> copy `webapp/` too.
5. Build 2-4: Py++ generation of the geometric module crashed:
   `OSError: [Errno 36] File name too long: 'bindings/geometric/_adjacency_list_less__boost_scope_listS_comma_...Partial_scope_VertexStruct...'`
   then for the class file `vector_less__boost_scope_adjacency_list_...`. The
   Boost.Graph types in `Partial.h` produce aliases of several hundred characters.
   A first attempt to rename long class aliases in `build_code_creator` did not
   reach the class creator. Final fix `docker/patch_pyplusplus.py`: in Py++'s
   `multiple_files.py`, `create_value_traits_header_name` and `split_class_impl`
   replace an alias longer than 120 characters by its first 80 characters plus a
   SHA-256 prefix for file, header-guard and register-function names (the Python
   name is unchanged). Build 5 then generated and compiled util/base/geometric,
   libompl and `thesis_RigidBodyPlanning`/`thesis_Benchmark` in about 12 min.
   `from ompl import geometric as og; og.Partial` imports.
6. `docker/run_demo.py`: headless copy of `Benchmark.benchmark()`
   (`demos.Demo(env, 0, ITERS, 1000, seed, sampler)`, `init_benchmark_mode(0, ITERS, STEP)`,
   `plan()`, `get_benchmark_results()`), PyBullet `p.DIRECT` (the camera falls back
   to the CPU TinyRenderer), stdout of the planner redirected to a log as the
   authors did. The scenes load `../models/...` and the samplers write
   `./sample_data/`, so the script runs in `<out>/work` with a link
   `<out>/models` -> the front end's models (image stays read-only, runs as a
   non-root user).
7. Smoke tests: 100 iterations (no solution, 4-5 s per run); 1000 iterations camera
   seed 1: first solution at iteration 700, cost 11.755, 79 s. SciPy warned about
   NumPy 1.17.4 (apt's python3-numpy satisfied `numpy<1.24`) -> `pip install numpy==1.23.5`.
8. Run 1 (full, 12 seeds per sampler): FAIL (below). Run 2 (seeds 1-4, both samplers)
   to check repeatability: see Result.

## Result

Run 1 (summary lines of its log), door environment, 1000
iterations, checkpoints every 50 (last checkpoint is 950: `Partial.cpp:336` records
while `iterationCount < numIterations`):

```
[demo] default seed  1: 20 checkpoints, first solved at 650, final cost 11.557, 7 solved checkpoints, 87 s
[demo] default seed  4: 20 checkpoints, first solved at None, final cost inf, 0 solved checkpoints, 76 s
...
[demo] default iter   500: success  2/12 mean cost 15.661
[demo] default iter   950: success  7/12 mean cost 12.633
[demo] camera  seed  5: 20 checkpoints, first solved at None, final cost inf, 0 solved checkpoints, 72 s
...
[demo] camera  iter   500: success  4/12 mean cost 14.990
[demo] camera  iter   750: success 10/12 mean cost 12.449
[demo] camera  iter   950: success 11/12 mean cost 11.701
[demo] camera sampler: 11/12 solved at iteration 950, 100 % first at None; default sampler: 7/12 solved at iteration 950, 100 % first at None (paper door: camera ~500, default ~800)
[demo] RESULT: FAIL
```

Success per checkpoint (run 1):

| iteration | 200 | 400 | 500 | 600 | 650 | 700 | 750 | 800 | 950 |
| --- | --- | --- | --- | --- | --- | --- | --- | --- | --- |
| default | 1/12 | 2/12 | 2/12 | 4/12 | 6/12 | 7/12 | 7/12 | 7/12 | 7/12 |
| camera | 1/12 | 2/12 | 4/12 | 6/12 | 7/12 | 8/12 | 10/12 | 11/12 | 11/12 |

Unsolved at 950: default seeds 4, 9, 10, 11, 12; camera seed 5. Wall time per run:
default 76-103 s (mean 88.5 s), camera 72-86 s (mean 77.7 s).

Paper vs ours (door environment):

| quantity | paper (Fig. 7a, Sec. VI-A) | ours (run 1) |
| --- | --- | --- |
| budget | up to 1200 s planning time | 1000 iterations, ~80-90 s per run |
| camera sampler success | 100 % at ~500 s; ~10-20 % at ~90 s (read from plot) | 11/12 (92 %) at iteration 950 |
| default sampler success | 100 % at ~800 s; ~15 % at ~90 s (read from plot) | 7/12 (58 %) at iteration 950 |
| mean cost when shown | ~13 (camera, 300-400 s) falling to ~9 at 1200 s | camera 11.70, default 12.63 at iteration 950 |
| camera better than default | yes | yes (success and cost) |

Run 2 (seeds 1-4 only, both samplers) reproduced run 1 exactly: the
per-checkpoint costs of seeds 1-4 in run 2's `costs_*.csv` are identical to the first
four rows of run 1's `costs_*.csv` (checked with `diff`), so the runs are deterministic
for a given seed; only wall times differ (default 83-113 s, camera 81-94 s). Its own
summary line printed `[demo] RESULT: PASS` (camera 4/4, 100 % first at 750; default
3/4), but that is a 4-seed subset, not the 12-seed criterion; the result stands on
run 1.

## How to reproduce

```
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/janisfreund__path-tree-optimization.git
cd janisfreund__path-tree-optimization
docker build --progress=plain -t osrr/janisfreund__path-tree-optimization:demo .
mkdir -p out && chmod 777 out
docker run --rm --cpus=3 -e NVIDIA_VISIBLE_DEVICES=void -e PTO_OUT=/out -v "$PWD/out":/out \
    osrr/janisfreund__path-tree-optimization:demo
```

About 35 min on 3 CPUs. `PTO_SEEDS`, `PTO_ITERS`, `PTO_STEP`, `PTO_SAMPLERS`
(`default,camera`) and `PTO_ENV` (`door`, `toy`, `sar`, `obs`, `parking`) change the
run; per-seed costs are written to `costs_<sampler>.csv` (inf = unsolved). The C++
toy demo runs with `docker run --rm ... thesis_RigidBodyPlanning`.

## Limitations / notes

- Budget mismatch: the paper plots success against planning time (up to 1200 s,
  probably with `benchmark_legacy`, which reruns the planner for each time limit),
  the repository's current `benchmarks.py` against iterations (0-1000). We used the
  repository's iteration mode; 1000 iterations took ~80-90 s on 3 CPUs of our machine,
  so only the start of the paper's curves is covered. Running to 1200 s per seed
  would take roughly 24 runs x 20 min, not attempted.
- The pass criterion was formulated in iterations from the paper's numbers, which are
  seconds (noticed during run 1, not changed). The direction of the paper's claim
  (camera sampler solves more runs, at lower cost) is reproduced in this window; the
  absolute numbers are not compared like for like.
- Only the door scenario was run; search and rescue, warehouse and parking were not.
- The camera image is rendered with PyBullet's CPU TinyRenderer in DIRECT mode
  (the code asks for `ER_BULLET_HARDWARE_OPENGL`, which needs the GUI). Do the
  colour thresholds in `target_found` behave identically under both renderers?
  Not checked.
- Py++ file names were shortened by a patch to the generator tool (not to this
  repository's files). Only the util/base/geometric Python modules are built
  (control, tools and app are not used by thesis-pybullet).
- The planner prints "No solution found" at the end of every benchmark-mode run even
  when checkpoints have solutions; the CSV costs are the measured quantity.
- CPU only; no GPU path exists or is needed.

## Reviewer note (2026-12-20)

Checked: the log of run 1 ends with camera 11/12 and default 7/12 solved at iteration 950 and `[demo] RESULT: FAIL`, as reported. The paper text (Sec. VI-A) gives "100% success rate after around 500 seconds ... around 800 seconds", so Fig. 7 is in seconds, while our budget was 1000 iterations (about 80-90 s per run); the criterion was written in iterations and was not changed, and the result is FAIL on it. The experiment code is in the authors' second public repo `janisfreund/thesis-pybullet` (last push 2023-03-02).

The result stays `partial`: the planner and the paper's door experiment run, and the camera sampler beats the default sampler in solved runs and cost, as in the paper, but the pre-set criterion fails, only the door scenario of four was run, the budget covers only the start of Fig. 7, and the camera images were rendered with PyBullet's CPU TinyRenderer instead of the OpenGL renderer the authors request, which may change what the camera sampler sees.
