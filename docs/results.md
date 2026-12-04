# Results

- **Instances**: 45 spprclib (`.sppcc`) and 31 Roberti (`.vrp`) from
  [cptp](https://github.com/spoorendonk/cptp), 56 Solomon RCSPP (`.graph`)
  from [rcspp_dataset](https://github.com/spoorendonk/rcspp_dataset), each at
  ng = 8, 16 and 24; 120 s per instance.
- **Machine**: a 16-core desktop (AMD Ryzen 9 3950X, 32 threads, 128 GB).
  bgspprc runs on a 32-thread pool in every mode, PathWyse on one thread.
- **Code**: bgspprc v0.2.0's CSVs, default build (`para_bidir_vec`) unless a
  table names the mode, at v0.2.0's CLI defaults (steps 10,1 for `.sppcc` and
  `.vrp`, a moving midpoint). The current defaults (ξ = 100, the midpoint
  fixed in the middle, a symmetric backward stopping rule) were compared
  with them in
  [#211](https://github.com/spoorendonk/bucket-graph-spprc/issues/211#issuecomment-7422487326)
  and [#224](https://github.com/spoorendonk/bucket-graph-spprc/issues/224#issuecomment-7425023925).
- **Metric**: sgm, the shifted geometric mean of the times, shift 1 s, a
  timeout counted as 120 s; mean, their arithmetic mean; a lead is
  (slower sgm + 1) / (faster sgm + 1). A failed or label-capped bgspprc run
  is left out; PathWyse's CSV records no status, so a PathWyse failure counts
  as a timeout. Bold marks the better sgm and solved count in each row of
  the PathWyse table, and the best sgm, mean and solved count per ng of the
  pull labelling table and per set and ng of the modes table; all of them on
  a tie.
- **PathWyse pairs**: ratio = (PathWyse sgm + 1) / (bgspprc sgm + 1), above
  1 where bgspprc is faster; its 95% CI is the percentile interval of 10,000
  seeded paired bootstrap resamples of the instances. Faster / tied / slower
  counts instances: a solve beats a timeout, and shifted times within 5% of
  each other tie.

## Known issues

- v0.2.0 prices at the base costs once its bucket arcs are rebuilt; the workaround and the other issues: [CHANGELOG](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/CHANGELOG.md#known-issues-in-020).
- v0.2.0 lacks the rank-1 cut API this site documents: pin `GIT_TAG` to a commit of `main`.
  <!-- compute_means: coverage -->
- The rcspp ng = 8 mode rows cover 37 of 56 instances: `para_bidir_base` has no result for R209–R211, RC101–RC108 and RC201–RC208.
  <!-- compute_means: end -->

## PathWyse

PathWyse 0.2.0 (Salani, Basso and Giuffrida, 2024) with the
two patches in `benchmarks/patches/` (no 2-cycle elimination; ng sets built as
bgspprc's), so both compute the same pure ng-relaxation; `.graph` left out.

<!-- compute_means: summary -->
| set      | ng | bgspprc sgm (s) | PathWyse sgm (s) | ratio (95% CI)     | bgspprc faster / tied / slower | solved (bgspprc / PathWyse) |
|----------|---:|----------------:|-----------------:|-------------------:|-------------------------------:|----------------------------:|
| spprclib |  8 |       **0.917** |            1.522 |  1.32× (1.16–1.55) |                    31 / 12 / 2 |           **44** / 42 of 45 |
| spprclib | 16 |       **2.048** |            4.284 |  1.73× (1.45–2.11) |                    34 / 11 / 0 |           **40** / 38 of 45 |
| spprclib | 24 |       **5.838** |           10.590 |  1.69× (1.41–2.06) |                    29 / 14 / 2 |           **38** / 31 of 45 |
| roberti  |  8 |       **0.551** |            2.330 |  2.15× (1.58–3.05) |                     28 / 2 / 1 |           **31** / 30 of 31 |
| roberti  | 16 |       **3.176** |            8.796 |  2.35× (1.91–2.88) |                     28 / 3 / 0 |       **28** / **28** of 31 |
| roberti  | 24 |      **14.813** |           26.824 |  1.76× (1.43–2.22) |                    19 / 11 / 1 |           **23** / 19 of 31 |
<!-- compute_means: end -->

## Parallel pull labelling

The 56 Solomon RCSPP instances, 120 s. The `paper` rows are quoted: they
summarize the per-instance `all_s` times (parallel, bidirectional and
vectorised pull labelling) published by
[Petersen and Spoorendonk (2025)](https://arxiv.org/abs/2511.01397), §6, on
the same machine with 32 threads and a 120 s limit, but from other code, a
build and a date of their own; not rerun here. Unlike the PathWyse table,
this one has no paired statistics (95% CI, faster / tied / slower): that
difference between the setups is in every pair, and a CI over the instances
does not cover it.

<!-- compute_means: rcspp -->
| ng | solver   |    sgm (s) |   mean (s) |    solved |
|---:|----------|-----------:|-----------:|----------:|
|  8 | bgspprc  |      1.884 |      5.640 | **56/56** |
|  8 | paper    |  **0.203** |  **0.406** | **56/56** |
| 16 | bgspprc  |      2.200 |      8.783 | **56/56** |
| 16 | paper    |  **0.526** |  **3.010** | **56/56** |
| 24 | bgspprc  |      2.588 |     15.433 |     52/56 |
| 24 | paper    |  **0.873** |  **9.123** | **53/56** |
<!-- compute_means: end -->

## Modes and SIMD

bgspprc per labeling mode: mono, `bidir` (forward and backward in turn) and
`para_bidir` (at once), with SIMD dominance (`_vec`) or without (`_base`).

<!-- compute_means: modes -->
| set       | ng | mode             |    sgm (s) |   mean (s) |    solved |
|-----------|---:|------------------|-----------:|-----------:|----------:|
| spprclib  |  8 | mono_base        |  **0.390** |  **3.026** | **44/45** |
| spprclib  |  8 | mono_vec         |      0.429 |      3.094 | **44/45** |
| spprclib  |  8 | bidir_base       |      0.922 |      7.170 | **44/45** |
| spprclib  |  8 | bidir_vec        |      0.941 |      7.309 | **44/45** |
| spprclib  |  8 | para_bidir_base  |      0.905 |      7.169 | **44/45** |
| spprclib  |  8 | para_bidir_vec   |      0.917 |      7.238 | **44/45** |
| spprclib  | 16 | mono_base        |      2.354 |  **7.058** | **44/45** |
| spprclib  | 16 | mono_vec         |      3.336 |      9.628 | **44/45** |
| spprclib  | 16 | bidir_base       |      1.997 |     15.773 |     40/45 |
| spprclib  | 16 | bidir_vec        |      2.224 |     16.100 |     40/45 |
| spprclib  | 16 | para_bidir_base  |  **1.875** |     15.586 |     40/45 |
| spprclib  | 16 | para_bidir_vec   |      2.048 |     15.801 |     40/45 |
| spprclib  | 24 | mono_base        |     16.323 |     46.133 |     34/45 |
| spprclib  | 24 | mono_vec         |     22.270 |     55.078 |     30/45 |
| spprclib  | 24 | bidir_base       |      5.286 |     25.308 | **38/45** |
| spprclib  | 24 | bidir_vec        |      6.533 |     27.552 | **38/45** |
| spprclib  | 24 | para_bidir_base  |  **4.869** | **24.788** | **38/45** |
| spprclib  | 24 | para_bidir_vec   |      5.838 |     26.725 | **38/45** |
| roberti   |  8 | mono_base        |      0.880 |      1.470 | **31/31** |
| roberti   |  8 | mono_vec         |      1.022 |      1.774 | **31/31** |
| roberti   |  8 | bidir_base       |      0.636 |      1.133 | **31/31** |
| roberti   |  8 | bidir_vec        |      0.697 |      1.246 | **31/31** |
| roberti   |  8 | para_bidir_base  |  **0.511** |  **0.851** | **31/31** |
| roberti   |  8 | para_bidir_vec   |      0.551 |      0.911 | **31/31** |
| roberti   | 16 | mono_base        |      7.750 |     28.426 |     27/31 |
| roberti   | 16 | mono_vec         |     10.484 |     32.769 |     25/31 |
| roberti   | 16 | bidir_base       |      3.239 |     15.128 | **28/31** |
| roberti   | 16 | bidir_vec        |      3.981 |     16.270 | **28/31** |
| roberti   | 16 | para_bidir_base  |  **2.649** | **14.165** | **28/31** |
| roberti   | 16 | para_bidir_vec   |      3.176 |     15.003 | **28/31** |
| roberti   | 24 | mono_base        |     43.841 |     70.594 |     17/31 |
| roberti   | 24 | mono_vec         |     57.345 |     79.861 |     15/31 |
| roberti   | 24 | bidir_base       |     14.247 |     42.547 |     24/31 |
| roberti   | 24 | bidir_vec        |     19.242 |     48.893 |     23/31 |
| roberti   | 24 | para_bidir_base  | **11.300** | **38.679** | **25/31** |
| roberti   | 24 | para_bidir_vec   |     14.813 |     44.346 |     23/31 |
| rcspp     |  8 | mono_base        |      1.100 |      2.627 | **37/37** |
| rcspp     |  8 | mono_vec         |  **1.090** |  **2.584** | **37/37** |
| rcspp     |  8 | bidir_base       |      2.015 |      7.497 | **37/37** |
| rcspp     |  8 | bidir_vec        |      2.071 |      7.654 | **37/37** |
| rcspp     |  8 | para_bidir_base  |      1.695 |      5.918 | **37/37** |
| rcspp     |  8 | para_bidir_vec   |      1.617 |      5.387 | **37/37** |
| rcspp     | 16 | mono_base        |  **1.578** |  **4.979** | **56/56** |
| rcspp     | 16 | mono_vec         |      1.598 |      5.134 | **56/56** |
| rcspp     | 16 | bidir_base       |      2.824 |     12.800 |     55/56 |
| rcspp     | 16 | bidir_vec        |      2.855 |     12.952 |     55/56 |
| rcspp     | 16 | para_bidir_base  |      2.222 |      8.913 | **56/56** |
| rcspp     | 16 | para_bidir_vec   |      2.200 |      8.783 | **56/56** |
| rcspp     | 24 | mono_base        |  **1.940** | **11.005** | **54/56** |
| rcspp     | 24 | mono_vec         |      1.974 |     11.567 | **54/56** |
| rcspp     | 24 | bidir_base       |      3.156 |     17.821 |     51/56 |
| rcspp     | 24 | bidir_vec        |      3.222 |     18.443 |     51/56 |
| rcspp     | 24 | para_bidir_base  |      2.532 |     14.792 |     52/56 |
| rcspp     | 24 | para_bidir_vec   |      2.588 |     15.433 |     52/56 |
<!-- compute_means: end -->

## Reproduce

```bash
# PathWyse table, as on the README
python3 benchmarks/compute_means.py summary
# PathWyse and bgspprc times per instance, as CSV
python3 benchmarks/compute_means.py pathwyse --rows
# Parallel pull labelling table
python3 benchmarks/compute_means.py rcspp
# Modes and SIMD table
python3 benchmarks/compute_means.py modes
# Check every marked table and claim on the README and this page
python3 benchmarks/compute_means.py --check README.md docs/results.md
# Rewrite them from the CSVs after a rerun
python3 benchmarks/compute_means.py --write README.md docs/results.md
# Fetch the benchmark instances (once)
benchmarks/fetch_instances.sh
# Rerun bgspprc, every mode, set and ng (hours)
benchmarks/regen_all_modes.sh
# Rerun PathWyse 0.2.0
for ng in 8 16 24; do
  benchmarks/run_pathwyse.sh --pathwyse 0.2.0 --ng "$ng" --timeout 120 --append \
    benchmarks/instances/spprclib benchmarks/instances/roberti
done
```
