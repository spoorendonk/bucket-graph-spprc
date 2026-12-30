# Development

How to build, test and change bucket-graph-spprc. The README and the docs
site cover using it; this file, outside the site, is for working on it, and
[formats.md](formats.md) has the instance files' grammar.
[engine-invariants.md](engine-invariants.md) is what to read before changing the
labelling engine.

## Compilers

The library needs a C++23 compiler and CMake 3.25: GCC 14, Clang 18, or Apple
clang 17 (Xcode 16.3) on. Configure picks up `g++-15` or `g++-14` when the
default `g++` is older; `CXX` or `-DCMAKE_CXX_COMPILER=` overrides it. The CLI,
tests and examples also need `<print>` (libstdc++ 14 or libc++ 17 on), which
configure checks for.

On macOS the Xcode Command Line Tools' Apple clang builds it as is (tested
with Apple clang 21):

```bash
xcode-select --install          # once, for Apple clang and libc++
brew install cmake ninja uv
uv venv && uv pip install -r requirements-dev.txt   # the lint and Python tools ctest runs
cmake -B build -G Ninja
cmake --build build
```

libc++ has no `<experimental/simd>`, so with Apple clang the engine's SIMD
loops take their scalar paths; a Homebrew GCC (libstdc++) builds them. So only a
libstdc++ build checks the SIMD paths. Clang takes the scalar paths too where
the target has AVX-512 (`-march=native` on such a machine), as the 512-bit
comparisons of libstdc++'s header do not compile there; GCC keeps SIMD on it. The
benchmark scripts run each solve under `timeout`: a recent macOS has one in
`/usr/bin`, and on an older one `brew install coreutils` adds GNU's as
`gtimeout`, which the scripts fall back on. With neither, they stop before the
first solve and say so.

## Tests

```bash
# Once, before configuring: the pinned lint and Python tools ctest also runs
# (without them configure warns and drops those tests)
uv venv && uv pip install -r requirements-dev.txt

ctest --test-dir build --output-on-failure -j"$(nproc)"   # everything
ctest --test-dir build -LE lint                           # without the lint tests
ctest --test-dir build -L '^unit_tests$'                  # one executable's cases
./build/test_runner "Bucket construction"                 # one Catch2 test case
./build/test_runner "*NgPath*"                            # cases matching a pattern
./build/test_runner --list-tests                          # every test case
```

The C++ tests use [Catch2](https://github.com/catchorg/Catch2) v3, fetched at
configure. ctest runs each test case as a test of its own, named
`<executable's test>: <test case>` and labelled with the executable's test
(`unit_tests`, `unit_tests_nosimd`, `thread_start`, `grid_ubsan`,
`cli_unit_tests`, and so on). `-L` and `-R` take a regex, so `-L unit_tests`
selects `unit_tests_nosimd` and `cli_unit_tests` too: anchor it,
`-L '^unit_tests$'`, for one executable's cases.
Compare doubles with `approx(x)` from `tests/approx.h`, the tolerance of
doctest's `Approx` the tests were written against (#300) as near as Catch2
gives it: 100 float epsilons of 1 + the expected value's magnitude, where
`Catch::Approx` alone is exact at 0.

When you write a test:

- The file is `tests/test_<module>.cpp`, and test case names are descriptive and
  unique within an executable. A file whose name does not say what it covers
  says so at its top.
- Register an executable with `bgspprc_discover_tests(<target> <name>)`.
- Every test target is built twice, normally and with `BGSPPRC_DISABLE_SIMD`, so
  a SIMD path that diverges from its scalar fallback fails the suite. Register
  both when adding a target.
- Catch2's assertions are not thread-safe. Never `CHECK` or `REQUIRE` in a task
  an executor may run on a worker thread, a resource's hooks under parallel
  bidir included: collect what the task saw and check it after.
- A test that needs a proven result calls `set_stage(Stage::Exact)`: a `Solver`
  starts at `Stage::Heuristic1`, whose empty result proves nothing.
- `tests/test_cli.sh` holds the docs to the binary: `docs/options.md` shows
  `--help` verbatim, and the README's example solve prints what the README
  shows. Change them with the CLI.

The Python suite, the lint and the docs checks are ctest tests only where
configure finds their tools; otherwise it warns and drops them. Read the
configure warnings before you trust a green run.

Besides the C++
tests, ctest runs the CLI's integration test (`tests/test_cli.sh`, which also
runs the README's example solve and compares `--help` with
[`docs/options.md`](../docs/options.md)), a benchmark smoke (two committed spprclib
instances through `benchmarks/run_benchmarks.sh`, checked against the
committed optima), the benchmark tooling's pytest suite, `results_tables`
(the tables in the README and on [`docs/results.md`](../docs/results.md) are what
`benchmarks/compute_means.py` makes of the committed CSVs), `version_sync`
(`CITATION.cff` and the FetchContent tag in [`docs/cpp.md`](../docs/cpp.md)
name `project(VERSION)`), and the docs checks below.

### Randomized harness

`test_fuzz` (`tests/test_fuzz.cpp`, #262) generates small random instances
from a seed, solves each through a random sequence of the calls column
generation makes (duals, cuts, theta, elimination, fixing, warm labels,
rebuilds, also over changed consumptions and windows, enumeration) under a random mix of resources, modes and options,
and checks every solve against a brute-force oracle written from the
resources' documented semantics: a complete solve has the oracle's best
cost, every path is feasible and priced as `cost_of()` and the oracle price
it, enumeration returns the oracle's set once each, and an incomplete solve
says so. A failure is shrunk to a minimal case and printed in a text form
that `--replay` runs again. A sweep of 100 seeds or more also fails when it
checked nothing: no complete exact solve with a path below theta, no
complete enumeration with one to return, or no path at all. ctest runs 300
seeds (`fuzz_smoke`, and `fuzz_nosimd_smoke` without SIMD), a few seconds.

```bash
./build/test_fuzz                                # the gate's 300 seeds
./build/test_fuzz --seeds 0:100000 --no-shrink   # a longer sweep, about 3 min
./build/test_fuzz --replay case.txt              # one case, from a failure's text
```

`--out DIR` writes each failure's case to `DIR`, `--verbose` names each seed
before it runs, and `--isolate` runs each case in a child process, so an
assertion abort is a failure the shrinker reduces too.

## Build and gate

The local gate is the three blocks under `## Build & Test` in
[AGENTS.md](https://github.com/spoorendonk/bucket-graph-spprc/blob/main/AGENTS.md):
clean, build (Ninja when installed), and test: every ctest test but the
`clang_tidy:` ones, then clang-tidy on what the push reaches. The `pre-push`
hook in `.githooks/` runs them in a fresh worktree of the pushed commit, after
checking for a review receipt; configuring the build once points
`core.hooksPath` at `.githooks` (`-DBGSPPRC_INSTALL_GIT_HOOKS=OFF` opts
out; configure never writes the `core.hooksPath` of a project that embeds
bgspprc). The hooks, the review receipt and the lint are under
[Hooks and lint](#hooks-and-lint).

The blocks must run unattended on stock Ubuntu 24.04 (configure picks `g++-14`
over its GCC 13) and on macOS, which has no `nproc`: there the job count comes
from `OMP_NUM_THREADS`, where pre-push puts its jobs cap, else from `getconf`.

The root `CMakeLists.txt` defines every target but those of `examples/`;
dependencies come by FetchContent. What must not reach a project that embeds the
library (the CLI, tests and examples, the compile database, `core.hooksPath`,
the lint) is off unless `PROJECT_IS_TOP_LEVEL`. `.clangd` reads
`build/compile_commands.json`, so symbol lookup needs a configured build.

A target that compiles `cli/main.cpp` or `tests/test_stress.cpp` joins the Ninja
job pool `bgspprc_heavy`, described below. A new translation unit joins
`BGSPPRC_LINT_UNITS`.

The two heaviest translation units to compile at -O2 are
`tests/test_stress.cpp` (about 2.2 GB, in both test runners) and
`cli/main.cpp` (about 1.4 GB, in each CLI: two, and with the tests
`bgspprc-solve-ng2` and `bgspprc-solve-r1c`, about 1.9 GB for its two
`BGSPPRC_R1C_WORDS` widths; each more adds to it); the next,
`tests/test_resource.cpp`, takes about 1.2 GB.
Ninja compiles at most `BGSPPRC_HEAVY_COMPILE_JOBS` of the two at once (job
pool `bgspprc_heavy`), by default one per 6 GiB of the host's memory, so a
`-j` build sized for its CPUs does not run them all side by side (#225). The
other units are not capped. Other generators have no pools.

## Versions

A version bump changes `project(VERSION)`, `CITATION.cff`'s `version`, the
FetchContent `GIT_TAG` in `docs/cpp.md` and the `version` of the README's
software BibTeX together: the `version_sync` test fails otherwise.

## Hooks and lint

The git hooks in `.githooks/` are tracked shell files and the whole gate:
no test runs on GitHub when you push. The hooks need nothing installed but the
project's own tools. Leave the provenance line at the top of each in place when
you edit it. No Claude Code hooks are kept here: `.claude/` is ignored local
tooling.

- **pre-commit** formats the staged C++ files with clang-format, says which it
  changed, then checks every tracked C++ file (`--dry-run -Werror`).
- **commit-msg** enforces Conventional Commits (`feat`, `fix`, `refactor`,
  `test`, `docs`, `style`, `perf`, `chore`, `build`, `ci`) and warns of a
  subject over 72 characters. It refuses a subject that would close an issue
  (`fix: #12 ...`) unless the body closes it too: write `fix(#12): ...`.
- **pre-push** refuses merge commits and unsquashed `fixup!`/`squash!`/`amend!`
  commits on main, and a HEAD without a review receipt (`AGENTS.md` has the
  commands); then it runs the **Build & Test** blocks (a docs-only push skips
  them unless it touches a `ci-code` path) through `local-ci`, the script beside
  it. The `test` block calls `tidy`, the other script there, which runs
  clang-tidy on what the push reaches.

No workflow runs on a push but `.github/workflows/docs.yml`, which only deploys
the docs site. A workflow added later runs only on `workflow_dispatch` or a
`schedule` at most weekly.

Lint runs as ctest tests (`cmake/Lint.cmake`, label `lint`). Its tools are
pinned, clang-format and clang-tidy at 22.1.8 exactly (`.clang-format-version`,
`requirements-dev.txt`), and found in `.venv/bin` first. pre-commit and
configure skip a tool at another version with a warning, so such a machine
pushes unlinted. Never bump a pin in this repository alone.

The `test` block runs every lint test but the `clang_tidy:` ones, then
`.githooks/tidy`, which runs those a change since `origin/main` reaches: a
changed source as its own unit, a changed header through a one-line stub unit,
not through the units that include it, and every unit when `.clang-tidy`
changed. It starts a unit only while memory allows, and caches the passes
outside the checkout, for later pushes too. `--errors config` keeps every
finding an error; without it naming and style only warn. It needs a Ninja build:
without one it runs the tests through ctest, every one when a header changed,
uncached. No scheduled job lints the rest, so after a header change run the whole
lint yourself (`python3 .githooks/tidy --all --errors config`, on a fresh build):
a finding in a template shows only in a unit that instantiates it.

A finding is fixed, not silenced, a type error too. `.clang-tidy` gives a reason
for each disabled check, and only two are accepted: the check fights a
convention this code holds on purpose, or it is a defect in clang-tidy itself.

`.clang-format` and `.clang-tidy` enforce the style (Google-based) and the
naming: `lower_case` functions, variables and namespaces, `CamelCase` types, a
trailing `_` on private members. Short capitals that mirror the papers are
allowed (`L`/`L0`, `P`/`D`, `N`/`W`/`A`). Constants are not case-checked (`INF`,
`EPS`, `NEG_INF` in `types.h`; tuning knobs are `kCamelCase`): follow the
surrounding file.

## Python tooling

The Python here is benchmark tooling in `benchmarks/` (tests:
`benchmarks/test_<module>.py`, pytest), `docs/conf.py` and `docs/figures/*.py`;
it is not a package. The scripts need Python 3.10 or later: where `python3` is
older, as macOS's own is, run them with `.venv/bin/python`. `pyproject.toml`
holds only the `docs` dependency group: never `uv sync`, which removes the tools
`requirements-dev.txt` put in `.venv`.
Write full type annotations (`mypy --strict`), built-in generics and `|` unions.
`ruff format` and `ruff check --fix` fix most lint findings (`ruff.toml`).

## Documentation site

The site at <https://spoorendonk.dk/bucket-graph-spprc/> is built with Sphinx
from `docs/`: `docs/index.md` includes the README, and beside it are the
quick reference, options, results and method (`internals.md`) pages, and a
C++ reference (Doxygen XML of the
user-facing headers, rendered by Breathe; `CPP_HEADERS` in `docs/conf.py`
lists them). It also writes `llms.txt` and `llms-full.txt`, the latter with
the README and those headers appended. Build it with `doxygen` on PATH:

```bash
uv run --only-group docs sphinx-build -W -b html docs build/docs/html
```

`-W` turns warnings into errors; the build is warning-free. The Sphinx packages
are the `docs` dependency group of `pyproject.toml`, which holds nothing else:
`uv run --only-group docs` installs them into `.venv`, beside the tools from
`requirements-dev.txt`. Don't `uv sync`, which removes those. In a linked
worktree, run it from the main checkout, or install the group there with
`uv pip install --group docs`: `uv run` would make the worktree a `.venv` of
its own with the docs group alone, and configure, which takes the worktree's
`.venv` before the main checkout's, would then find no pytest there. With the
group installed that way, build the site with:

```bash
.venv/bin/python -m sphinx -W -E -q -b html docs build/docs/html
```

The gate keeps the build warning-free: the ctest test `docs_build` (label
`docs`) runs it, into the build directory's `docs/html`, when configure finds
`doxygen` and the `.venv` Python has the `docs` group. Without either,
configure warns and the test is not registered. A push that changes only the
README or files under `docs/` still runs the gate (the `ci-code` block in
`AGENTS.md`).

The `docs` workflow (`.github/workflows/docs.yml`) builds the site and deploys
it to GitHub Pages. It runs on a release tag (`v` and a digit), by hand
(`gh workflow run docs.yml`), or on a push to main that changes what the site
is built from (the workflow's `paths` list: the pages, the README, `CMakeLists.txt`,
the headers in `CPP_HEADERS` and `pyproject.toml`; a header added to
`CPP_HEADERS` goes in that list too), so the site shows the head of main. It
never runs on another branch or a pull request and runs no tests: the local
gate is the CI. The sidebar and `llms.txt` name the version the site
was built from, read from `git describe` over the release tags: the tag for a
tag deploy, or `v0.2.0+ (<commit>)`, the last tag and the short commit, for a
build from main.

The accent colour is set in `docs/conf.py`. The landing page's figure, the
sidebar logos and the favicon in `docs/figures/` are drawn from the library's
own bucket graph: `bucket_graph.cpp` solves a small SPPRC and dumps its
buckets, bucket arcs and optimal path, and
`make_bucket_graph.py` checks the dump against the problem data and draws it:

```bash
cmake --build build --target docs_bucket_graph
python3 docs/figures/make_bucket_graph.py build/docs_bucket_graph
```

The script needs Python 3.10 or later. Then `python3 docs/figures/make_card.py`
draws the link cards from the committed light figure: `bucket-graph-card.png`
(the 1200×627 Open Graph image that gives a link to the site its preview on
LinkedIn and elsewhere, which render no SVG) and `github-card.png` (1280×640,
the repository's social preview, uploaded by hand under Settings → General →
Social preview). It needs the Inter font, fontconfig's `fc-match`, the cairo
library (`brew install cairo` on macOS) and `uvx`, which fetches cairosvg.
The ctest test `docs_figure` (label `docs`) fails when the committed SVGs are
not what the script draws, so run it after a change that moves the bucket graph;
it does not check the cards, so run make_card.py after it too.

## Rank-1 cut layout

`R1CResource` (`r1c.h`) packs each cut's running sum mod d into a field of
⌈log2 d⌉ bits, in cut order, in `Words` 64-bit words (`BasicR1C*<Words>`;
`R1C*` is one word, `State = uint64_t`, a 3/2 cut is bit c). 1-bit
numerator-1 cuts take an XOR toggle; dominance is `s1 & ~s2` on 1-bit fields
plus a packed field-wise `>` on 2- and 3-bit ones.

`set_cuts` takes `R1Cut` (multipliers, arc memory; d reduced to the smallest
common one) or `R1VertexCut` (pull-rcspp's form: `(vertex, numerator)`, d as
given, vertex memory: an arc keeps the sum iff both ends are in memory ∪
coefficient vertices, read from a `ProblemView`), both normalized into one
private `NormCut` and built once. Refusals throw `R1CError` (`R1CErrc` code,
cut, vertex), a `std::invalid_argument`.

- `set_cuts(cuts, n_vertices, n_arcs)` is global: every cut's field at every
  vertex, one table row kept inline.
- The `ProblemView` overloads are per-vertex: a cut's field sits only at the
  vertices of M', at the lowest place free at all of them, else at each
  vertex's own lowest free place. Which cuts fit is decided by gap-free
  per-vertex packing, which is also the layout where the shared places would
  leave a cut out. Each vertex keeps its masks and its fields' β and d, not a
  full row.

A state is in the layout of the vertex it is at, so `extend_along_arc` keeps a
field whose places at the arc's ends agree by mask and moves the others
tail→head (Forward) or head→tail (Backward), and anything reading a state's
bits must use `field(cut, vertex)`.

The static `fit(cuts, view)` packs as the per-vertex `set_cuts` does, without
throwing for room, through the same `pack_per_vertex`:
`R1CFit{unplaced, bit_fails}`, where an unplaced cut takes no room, so
`set_cuts` accepts the placed ones, though possibly in other slots. That
packing is not monotone in width: an `R1Cut` whose d reduces gets a narrower
field and may pack differently from its `R1VertexCut` twin.

## Benchmark tables

[`benchmarks/README.md`](../benchmarks/README.md) has the instance sets, the
scripts and how to reproduce each table. Beside what it says:

- Every table and every number from runs in the README and `docs/results.md`
  comes from `benchmarks/compute_means.py`: `--check` (the `results_tables`
  test) fails where a page differs, `--write` rewrites the marked tables and
  claims. The one exception is the tables on VRPSolver's pricing problems and the
  text beside them: the rows per file are private, so nothing checks them, and
  after a rerun of `run_pricing_comparison.py` both pages are edited by hand.
  Never commit a materialized join CSV.
  `python3 benchmarks/compute_means.py pathwyse11-summary` prints the README's
  results table (Python 3.10 or later; on macOS `.venv/bin/python`), and `ctest --test-dir build -R 'benchmark_smoke|results_tables'`
  runs the benchmark smoke and the table check.
- A table's footnote comes from the script too, inside the table's marks:
  `UNBOUNDED_NG`, the instance whose ng relaxation has no finite optimum with
  cost-ranked sets, is left out with one unless a solver solved it (#345).
- A rerun gets a CSV of its own (`BGSPPRC_CSV=FILE`): the committed
  `bgspprc.csv` has its rcspp rows with capacity as the first resource, and the
  scripts refuse to mix the two orders.
- Timings to publish use the benchmark build (`-DBGSPPRC_BENCHMARK_BUILD=ON`);
  the gate stays at `-O2`.
- Instances and reference optima are fetched, not committed
  (`benchmarks/fetch_instances.sh`); a new reference value goes to
  rcspp-dataset. The prize-collecting set has its own DOI and licence: cite it,
  and commit nothing of it.

The benchmark tables in the README and on the results page come solely from
`benchmarks/compute_means.py`, which reads the source CSVs (`bgspprc.csv`,
`pathwyse.csv`, `pull_algo_runtimes.csv`, and for the PathWyse 1.1.0 table
`pathwyse-1.1.0/{bgspprc,pathwyse}.csv`, committed since #156, so `--check`
needs them) and joins them in memory; there are no committed
`comparison_*.csv` files. The arc elimination and bucket fixing
tables come from `gap-study/`, `run_gap_study.py`'s merged rows, shifted by
`GAP_SHIFT` = 0.1 s (#298). The other tables show the committed runs at
`SHIFT` = 0.01 s (#254), with the geometric mean without a shift beside each
shifted one; the superseded tables (`summary`, `pathwyse`, `modes`) keep 1 s. TL → 120 s in every table. Where the PathWyse 1.1.0 CSVs have `peak_kib`, its
tables show peak memory too;
`--rows` dumps the per-row joins for spot-checking, and `--check` fails where
a page's marked table or claim differs from what it generates now; `--write`
rewrites them. A claim is a number from runs inside prose (the ranges
against PathWyse and pull labelling, peak memory, 30 threads against two, the
results page's cost agreement),
worded by the script so that it stays true whatever the rows say, between
inline marks on one line; the coverage lines under the pull labelling table
are a block mark like a table's, empty when every run has a result. Put no other number from runs in prose: point at the table. A materialized join CSV would go stale against `bgspprc.csv`.

`bgspprc.csv` encodes rcspp as `set ∈ {ng8, ng16, ng24}` (one per ng
directory). Canonicalize to a single `rcspp` bucket before grouping by set
(`compute_means.py` does this via `SET_DISPLAY`). The PathWyse 1.1.0 tables
take rcspp rows, each directory at its own ng (`pathwyse11_set`), since
`run_pathwyse.sh` gives PathWyse the files' ng sets (#284). Rows of one table must have one resource order
(`one_order` on the column `first_resource`, #291): a row without it, as in
the committed `bgspprc.csv`, had capacity first. The superseded PathWyse 0.2.0 tables exclude
rcspp (`INCLUDED_SETS = {spprclib, roberti}`), because 0.2.0 builds its own sets,
which are not a `.graph` file's. rcspp is also compared against the paper
(`pull_algo_runtimes.csv`), from `pathwyse-1.1.0/bgspprc.csv`, whose ng 16 rows
are for that table alone.
