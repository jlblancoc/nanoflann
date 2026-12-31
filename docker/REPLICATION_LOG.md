---
venue: RAL
year: 2026
repo: jlblancoc__nanoflann
url: https://github.com/jlblancoc/nanoflann
commit: "0756985"
paper: "nanoflann: A Header-Only KD-Tree Library for Exact Nearest-Neighbor Search on Compile-Time Product Manifolds"
languages: C++ (Python for our evaluation)
ros: none
upstream_docker: none
replication_files: "Dockerfile, docker/run_demo.sh, docker/evaluate.py, docker/verify_exact.cpp, docker/verify_incremental.cpp, docker/verify_nigh.cpp, docker/kitti_loader_bin.cpp, docker/kitti_to_tum.py, docker/fetch_kitti.py"
base_image: "ubuntu:24.04"
gpu_required: "no"
data: "KITTI odometry ground-truth poses (00, 02, 05, 06, 08) and the first 80 scans of sequence 00 (152 MB, KITTI's public S3 files); random data for Tables II and III, as in the paper. MulRan is behind a request form and was not used"
demo: "Authors' benchmark programs (MRPT/nanoflann-benchmark) for Tables III and IV, RRT*, Fig. 4 and the Euclidean comparison, plus own exactness checks with an independent exhaustive search"
run_command: "docker build -t nanoflann-demo . && docker run --rm --cpus=2 -v <data>/dataset:/data:ro -v <results>:/out nanoflann-demo"
result: partial
result_detail: "Exactness confirmed: recall 1.0 against an own exhaustive search in all 8 spaces up to N=1e6 and under churn. Table IV KITTI rows equal to the paper in every digit (154215 of 154215 per-query recalls). Table III, RRT*, Fig. 4 and Sec. VI-A within our limits. Own criterion missed only for Table II timings, whose script is not published: speed-up over brute force larger than in the paper (SO(2) 2864 vs 1399, S2 1468 vs 493, SE(3) 153 vs 54.7; allowed factor 2), block bound gains 9.7x instead of 30x (the 450 us of the paper is the value for N=3e5 in the authors' first result file; for N=1e5 their files give 6.3x), time spread over sign conventions 1.26 (limit 1.25; 1.04 on a quiet computer). MulRan rows not run"
fixes: "KITTI scans read without MOLA/ROS, including MOLA's 0.205 degree lift of the points; KITTI poses converted to TUM format; own program for Table II; own check of nigh's SE(3) exactness, which the published script assumes; no upstream file changed"
image_size: 3.3 GB
build_minutes: 10
work_minutes: 130
date: "2026-12-30"
---

## Summary

The library is exact, as the paper says. An exhaustive search with our own distance formulas agrees with it in every query: eight spaces, up to
one million points, k = 1 and k = 8, and also for the incremental index while points are added and removed. The five KITTI rows of Table IV
come out equal to the paper in every printed digit, and query by query equal to the authors' result files. The comparisons with nigh, MPNN and
ikd-Tree, the RRT* experiment and the Euclidean comparison are within the limits that we set before the first run.

The criterion is still **not met**, because of the timings of Table II. Its script is not published, so we wrote the program. Our tree is two to
three times as fast relative to brute force as in the paper, more than the factor 2 that we allowed, and the block-level quaternion bound saves
10 times instead of 30 (the 30 seems to mix two values of N, see "Test of this branch"). The result is therefore `partial`. The MulRan rows of Table IV were not run (request form).

## Repository

Header-only library, `include/nanoflann.hpp`, commit 0756985 (version 2.1.1 plus fixes). To this paper belong the product manifolds
(`Manifold_Adaptor` with `Rn`, `SO2`, `SO3`, `Sn`, `SE2`, `SE3`, `Torus`, `Product`) and the incremental index with its
multi-threaded version. The Euclidean core is older.

The paper's benchmarks are in https://github.com/MRPT/nanoflann-benchmark (used: dcb8191), with the baselines pinned to commits and
the authors' result files. **Not there:** the program for Table II, the seam and the sign-convention experiment. Issues, pull requests and
branches of both repositories were looked through; they do not contain it.

The paper was read from arXiv (2610.15215v1); Tables II to IV were checked in the page image.

## Steps

1. **Criterion** (limits for C1 to C7) written before the first run and not changed.
2. **Image:** Ubuntu 24.04 with GCC 13.3, as in the paper; `-O3 -march=native`, 2 build jobs. The authors' benchmarks built without changes,
   except the KITTI reader of the incremental benchmark, which needs MOLA/MRPT.
3. **Data:** KITTI poses and scans were already on our machine; `docker/fetch_kitti.py` was tested and gives identical files.
4. **Table IV:** passed at the first run. The ground truth was checked again with rotation matrices instead of quaternions: the recalls of the
   canonical naive search equal the authors' files in 51404 of 51405 queries (sequence 06, w = 50 has one that differs).
5. **Table II and exactness, first run:** two mistakes of ours. (a) The variant without the block bound lacked the trait
   `is_manifold_metric`, so it ran as a Euclidean search. (b) The agreement with nigh was compared for nigh's real metric, not for the one
   written in the paper (see Notes). Both were corrected, and queries not searched before were added to test an effect of the CPU cache.
   The speed-ups failed in the first run (SO(2) 3455, S2 1635, SE(3) 184, SO(3)² 17.9) and again in the second.
6. **Fig. 4, first run:** 4818273 live points instead of the authors' 4818272. Cause: MOLA lifts every KITTI point by 0.205° (a calibration
   correction) and our reader did not. With the lift the number is exactly 4818272. That first run was stopped and repeated.
7. **Runs:** one container at a time, `--cpus=2 --cpuset-cpus=6,7 --memory=24g`, no GPU. Intel i7-11700KF (paper: Ryzen 7 2700X). The host was
   shared, with a load of 8 to 15 on 16 threads in all timings, so ratios are compared, not times.

## Result

| Criterion | Outcome |
| --- | --- |
| C1 exactness | **pass** |
| C2 Table II and Sec. VI-B | **FAIL**: recalls pass; 3 speed-ups, bound ratio and sign spread do not |
| C3 Table III, 5 runs | pass |
| C4 Table IV, KITTI, 5 runs | pass |
| C5 RRT*, 5 runs | pass (a later run under more load missed one limit, see below) |
| C6 Fig. 4, 5 runs | pass |
| C7 Sec. VI-A, 3 runs | pass |

**Table II** (N = 10⁶, second run; median of 5 passes over 2000 queries)

| Space | recall ours | naive: paper / here | t_KD µs: paper / here | t_BF µs: paper / here | speed-up: paper / here |
| --- | --- | --- | --- | --- | --- |
| SO(2) | 1.00 | 1.00 / 1.00 | 3.3 / 1.2 | 4573 / 3508 | 1399 / **2864** |
| S² | 1.00 | 1.00 / 1.00 | 6.0 / 2.2 | 2936 / 3296 | 493 / **1468** |
| SO(3) | 1.00 | 0.50 / 0.50 | 139 / 87 | 3826 / 3888 | 27.6 / 44.7 |
| SE(3) | 1.00 | 0.49 / 0.52 | 96 / 51 | 5252 / 7787 | 54.7 / **153** |
| SO(3)² | 1.00 | 0.26 / 0.26 | 747 / 549 | 6505 / 9387 | 8.7 / 17.1 |

With new queries in every pass the speed-ups are almost the same (2648, 1382, 39.8, 149, 17.4), so repeated queries in the cache do not explain the
difference. Is it the processor, or the unpublished program? Not known.

Other numbers of Sec. VI-B: naive recall at the ±π seam 0.973, 0.969, 0.975 on average over 30, 30 and 10 data sets for N = 10³, 10⁵, 10⁶
(paper 0.97, 0.99, 0.88; single data sets go down to 0.84); ours 1.00 in all. Naive recall with random / canonical signs 0.51 / 0.99 (paper
0.49 / 0.99). Our times for the three sign conventions 26.5 / 30.4 / 24.2 µs (paper 16.9 / 17.9 / 17.6). Without the block bound 257 µs instead of
26.5 µs, 9.7 times (paper 450 and 15, 30 times). Version 2.0.0 gives the same ratio (9.2 to 11.0), so the version is not the reason.

**Table III** (N = 10⁵, median of 5 runs)

| Library | SO(3) build ms: paper / here | SO(3) query µs | SE(3) build ms | SE(3) query µs |
| --- | --- | --- | --- | --- |
| nanoflann | 14 / 19 | 15 / 25.7 | 16 / 24 | 4.2 / 13.2 |
| nigh | 35 / 64 | 2.4 / 4.2 | 35 / 44 | 9.5 / 16.7 |
| MPNN | 195 / 223 | 45 / 65.8 | – | – |

All recalls 1.00. The order is that of the paper, but the lead over nigh on SE(3) is smaller: 1.26 times (1.22 to 1.44), paper 2.3.

**Table IV** (w_R = 15, k = 8; recalls identical in all runs; ours 1.000000 in all 30 cells)

| Seq. | N | naive canonical: paper / here | naive sign-cont. | re-rank | t_BF/t_KD |
| --- | --- | --- | --- | --- | --- |
| 00 | 4541 | 0.964 / 0.9637 | 0.808 / 0.8075 | 0.989 / 0.9888 | 7.1 / 7.4 |
| 02 | 4661 | 0.982 / 0.9824 | 0.867 / 0.8667 | 0.994 / 0.9944 | 5.7 / 6.3 |
| 05 | 2761 | 0.981 / 0.9806 | 0.853 / 0.8535 | 0.984 / 0.9843 | 4.3 / 4.4 |
| 06 | 1101 | 0.988 / 0.9879 | 0.486 / 0.4857 | 0.999 / 0.9992 | 3.4 / 3.3 |
| 08 | 4071 | 0.920 / 0.9202 | 0.893 / 0.8929 | 0.972 / 0.9722 | 5.2 / 6.3 |

**RRT\* on SE(2)**, 20000 iterations: naive tree wrong in 5.7 % of the queries (paper 5.7 %); agreement with nigh's metric 0.8345 (0.8345);
rebuilding costs 64.6 times the incremental index (57.6 to 66.9; paper 108, limit 54); the index takes 2.35 times as long as nigh (paper 1.7).
Three later single runs under more load gave 44.8, 46.4 and, with version 2.0.0, 52.0 for the first ratio, below the limit.

**Fig. 4** (80 frames, 4818272 live points, median of 5 runs)

| Method | update median ms: paper / here | update p95 ms | mean query µs | stored / live points | bytes per live point |
| --- | --- | --- | --- | --- | --- |
| incremental | 93 / 171 | 830 / 1546 | 7.3 / 12.7 | 1.3 / 1.34 | 241 / 207 |
| incremental, asynchronous | – / 138 | 110 / 239 (208 to 996) | – / 20.6 | – / 1.66 | – / 456 |
| ikd-Tree | 261 / 347 | – / 463 | – / 26.1 | – / 1.92 | 380 / 356 |
| rebuild per frame | 605 / 842 | – / 944 | – / 2.7 | 1 / 1.00 | – |
| Bentley–Saxe forest | – / 57 | – / 380 | 17.5 / 23.6 | 2 / 2.02 | – |

The p95 in this table is interpolated over 54 frames. The range in brackets is the benchmark's own p95, which is the third largest value.

**Sec. VI-A** (KITTI, 2 million points, 3 runs): query 1.5 to 1.8 µs, pico_tree 1.6 to 1.9, FLANN 2.0 to 2.2 (paper 1.17, 1.08, 1.18); brute
force 3700 to 5300 times slower (paper 3077). At d = 128 our query takes 4.2 to 4.7 ms and brute force 10.2 to 10.5 ms (paper 1.9 and 7.3).

```
[demo] RESULT: PASS; parts: loop
[demo] RESULT: PASS; parts: tests rrt lib
[demo] RESULT: PASS; parts: incremental
[demo] RESULT: PASS; parts: euclidean
[demo] RESULT: FAIL (5 checks failed: speedup SO2; speedup S2; speedup SE3; time spread over sign conventions; loose / block bound); parts: exact
```

The 136 unit tests of the repository pass; they do not count for the result.

## How to reproduce

```bash
git clone -b osrr-replication https://github.com/OpenSourceRoboticsRepos/jlblancoc__nanoflann.git
cd jlblancoc__nanoflann
docker build -t nanoflann-demo .
docker run --rm --cpus=2 nanoflann-demo                      # no data, about 20 min
pip install remotezip && python3 docker/fetch_kitti.py <data>
mkdir <results> && chmod 777 <results>
docker run --rm --cpus=2 --memory=24g -v <data>/dataset:/data:ro -v <results>:/out nanoflann-demo   # about 1 h
```

`-e PARTS="loop"` runs one part (tests, exact, lib, rrt, loop, incremental, euclidean); `-e REPS=1` runs it once. The program ends with
`FAIL` when a limit is missed; timing limits depend on the machine and its load.

## Limitations / notes

- **Not run:** the MulRan rows of Table IV (request form) and the ablation of Sec. VI-E.
- **nigh's metric.** The paper writes it as ‖Δt‖ + θ with θ the full rotation angle, and reports that both libraries choose the same neighbour in
  0.53 to 0.58 of the queries. We get 0.57, 0.54, 0.58 with that formula. But nigh computes `acos(|<p,q>|)`, which is θ/2
  (`space_so3_quaternion.hpp:74`), and is exact for ‖Δt‖ + θ/2. With nigh's real metric the agreement is 0.84 to 0.85. The conclusion of the
  paper, that the two problems differ, stays true. The formula of the paper is right for `SE3Space<double, 2>`: with this weight nigh itself
  gives 0.55 to 0.59 (see "Test of this branch"). The published benchmark uses the default weight 1.
- The published `bench_manifold.cpp` counts every SE(3) answer of nigh as correct without a check. Our own search confirms recall 1.00.
- The images are compiled with `-march=native` and may not run on another type of processor.
- Table II uses our own program: uniform random data, 2000 queries, leaf size 10, brute force with the library's `evalMetric`.

## Reviewer note (2026-12-30)
Checked with separate code from the pose files: the recall of the canonical naive search for sequences 05 and 06 (w = 15, k = 8) is 0.9806 and 0.9879, as in Table IV, and the per-query files of 00, 06 and 08 are identical to those of the authors in every recall column. The values of Table II for N = 10⁶ and the lines of Fig. 4 agree with the raw tables. `acos(|<p,q>|)`, half of the rotation angle, was read in the source of nigh. The missed part of the criterion concerns only timings of a program that we had to write ourselves, on a shared computer with another processor; it says nothing against the paper. The result stays `partial`.

## Test of this branch

This branch contains only the exactness check: `docker/Dockerfile`, `docker/run_demo.sh`, `docker/check_results.py`, `docker/verify_exact.cpp`
and `docker/verify_incremental.cpp` (the two C++ programs only formatted with the clang-format rules of the repository). The other files named
above, for the authors' benchmarks, are in the branch `osrr-replication` of our fork. The limits are the same.

Tested on 2026-12-30 with commit 0756985, still the current `master`; nanoflann-benchmark is still at dcb8191. Same computer, `--cpus=2 --memory=24g`,
image 379 MB. The computer was quieter than in the runs above (load given with each result).

| Run | Load | Result |
| --- | --- | --- |
| this branch, N up to 10⁵ | 1.5 to 2.7 | 116 s; exactness PASS, naive recall PASS, timing FAIL (block bound 5.5 times) |
| this branch, N up to 10⁶ | 2.3 to 6.7 | 578 s; exactness PASS, naive recall PASS, timing FAIL (5 speed-ups; block bound 6.0 times) |
| authors' `bench_loopclosure`, 5 runs | 0.5 to 0.9 | PASS; 154215 of 154215 recalls equal; t_BF/t_KD 7.1, 6.4, 4.3, 3.2, 5.3 (paper 7.1, 5.7, 4.3, 3.4, 5.2) |
| authors' `bench_manifold`, 3 runs | 1.5 to 2.6 | PASS; nigh/nanoflann on SE(3) 2.32, 2.40 and 0.99 (paper 2.3) |

**Table II on the quieter computer:** speed-ups 7738 (SO(2)), 3738 (S²), 75.3 (SO(3)), 212 (SE(3)) and 18.8 (SO(3)²). All five are now above the
factor 2, so the load was not the reason for the difference. The time spread over the sign conventions is 1.04, as in the paper (< 1.06).

**Order of the queries** (tried after these results, so it does not count for the criterion). If the exhaustive scan of each query runs directly
after its tree search, the scan replaces the tree in the CPU cache. 500 queries, N = 10⁶, two runs, load 4 to 5:

| Space | paper | queries one after another | scan between the queries |
| --- | --- | --- | --- |
| SO(2) | 1399 | 7978, 2724 | 1548, 1701 |
| S² | 493 | 1858, 3412 | 900, 909 |
| SO(3) | 27.6 | 48.7, 68.6 | 43.1, 43.9 |
| SE(3) | 54.7 | 249, 251 | 160, 171 |
| SO(3)² | 8.7 | 23.9, 19.6 | 17.5, 17.4 |

So the way of measuring changes the speed-up up to five times. It does not explain SE(3), and we do not know how the authors measured.

**Block bound.** The paper gives 450 µs without and 15 µs with the block bound for SO(3), N = 10⁵. The first version of
`manifoldLibTests/results/manifold_libs.csv` (nanoflann-benchmark df01bee, before the bound was added) has 94.3 µs for N = 10⁵ and 455.5 µs for
N = 3·10⁵; the current one has 15.1 and 29.0 µs. This gives 6.3 times for N = 10⁵ and 15.7 times for N = 3·10⁵. Ours: 5.9 to 9.3 times and 10.8 to
11.4 times (3 runs, load 4 to 6). The limit of 15 to 60 came from the 30 of the paper and was not changed, so this check still fails.

**nigh's metric.** On the data of `bench_manifold` (same generator and seeds) nigh returns the nearest pose of its own metric in all 2000 queries for
N = 10³, 10⁴ and 10⁵. Its choice is that of nanoflann in 0.846, 0.851, 0.841 of the queries with `SE3Space<double>`, and in 0.588, 0.551, 0.561 with
`SE3Space<double, 2>`, which is ‖Δt‖ + θ.

## Changes after the automatic review (2026-12-30)

CodeRabbit pointed out two mistakes in our scripts; both were right.
- If `verify_incremental` stopped without output, its checks were left out without a message, and the exactness line still said `PASS`. Now the demo ends with
  `RESULT: FAIL`, and `check_results.py` asks for results of all four incremental indexes.
- `REPS=0`, negative or non-numeric values made `verify_exact` crash. Now it prints its usage and stops; the same for `MAX_N` below 1000.

Tested with a program that stops at once in place of `verify_incremental`, with an empty `churn.csv`, and with `REPS` 0, -1 and `abc`.
The normal run (N up to 10⁵, load 5.8 to 6.9) has the same outcome as before: exactness PASS, naive recall PASS, timing FAIL (block bound 5.4 times).

Second automatic review, three more points of the same kind, all right:
- `check_results.py` now has the list of all exactness results that a complete run writes, and a missing one gives `exactness: FAIL`. Tested by removing each of the
  46 rows (N up to 10⁵) and 55 rows (N up to 10⁶) in turn: every case is reported, and the complete files pass.
- `MAX_N` and `REPS` must be whole numbers in a fixed range. Tested with -1, 999, 10²⁰, `1e5`, an empty value, 0, `abc` and `3x`.

The normal run (load 0.8 to 1.4) has the same outcome as before; the timing check fails for the block bound (5.5 times).
