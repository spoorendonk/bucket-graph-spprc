<!-- wcp: CLAUDE.md base=e6cb8efde227 type=cpp -->
<!-- wcp-declined: 996da8f2cf7d Communication Style -->
<!-- wcp-declined: 0c56c7b46579 Code Navigation -->
<!-- wcp-declined: aa64ca55c171 Development Workflow -->
<!-- wcp-declined: b95d9e68df99 Git Workflow -->
<!-- wcp-declined: 058a3f5e0313 Issue Tracking -->
<!-- wcp-declined: 2b4541d688e6 Commit Messages -->
<!-- wcp-declined: a6e5ec6d33d8 CLAUDE.md Discipline -->
<!-- wcp-declined: 6e3ad83d1cb5 Complexity -->
<!-- wcp-declined: 1a2483f6e234 Plan Adherence -->
<!-- wcp-declined: e1a2b49b4c80 Reference Correctness -->
<!-- wcp-declined: 027569c8a6fc Common Mistakes -->
<!-- wcp-declined: e9feadcddcb5 Testing (GoogleTest) -->
<!-- wcp-declined: 913ba5bd4d6f LSP -->
<!-- wcp-declined: 52f74794c76e Git Workflow -->
<!-- wcp-declined: 40f7d86bc594 Issue Tracking -->
## Quick reference

From a fresh clone on Linux (GCC 14+ or Clang 18+, CMake 3.25+):

```bash
uv venv && uv pip install -r requirements-dev.txt  # pinned lint tools and pytest, into .venv
cmake -B build -G Ninja && cmake --build build -j"$(nproc)"
ctest --test-dir build --output-on-failure -j"$(nproc)"  # the gate's tests; -LE lint skips lint
./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc  # cost=-135225.000  paths=1
./build/bgspprc-solve --help  # every option; docs/options.md shows it
```

The local gate is the `clean`, `build` and `test` blocks under **Build & Test**,
as `pre-push` runs them.

# Project: bucket-graph-spprc

## Overview

Header-only C++23 template library (`bgspprc`, `include/bgspprc/`) and CLI
(`bgspprc-solve`, `cli/`) for the resource-constrained shortest path problem:
the bucket graph labeling algorithm of Sadykov, Uchoa and Pessoa (2021, "BG2021"
in comments) with the resource interface of Sadykov et al. (2026, "Meta-Solver").
There is no Python package: the Python here is benchmark and docs tooling.

## Read before you start

- Before you change labels, dominance, the join, elimination, bucket fixing or
  the grid, or anything else in `bucket_graph.h`, `solver.h`, `label.h` or a
  resource: `dev/engine-invariants.md`.
- Before you change rank-1 cuts (`r1c.h`) or read a cut state's bits:
  `dev/development.md#rank-1-cut-layout`.
- Before you add or change a test, or a CMake target or source file:
  `dev/development.md#tests` and `dev/development.md#build-and-gate`.
- Before you edit a hook, a workflow, a pinned tool or a lint setting, or when a
  commit or push is refused: `dev/development.md#hooks-and-lint`.
- Before you edit Python: `dev/development.md#python-tooling`.
- Before you edit `docs/`, the README or a public header's comments:
  `dev/development.md#documentation-site`.
- Before you bump the version or cut a release: `dev/development.md#versions`.
- Before you run a benchmark, or touch a results CSV, a results table or a
  number from runs: `dev/development.md#benchmark-tables` and
  `benchmarks/README.md`. Full runs take hours.
- Before you build on macOS or with another compiler:
  `dev/development.md#compilers`.
- For the public API and what a result proves: `docs/cpp.md`. For the method
  (math, pseudocode, stages, citations): `docs/internals.md`. For CLI options
  and instance file grammars: `docs/options.md`, `dev/formats.md`.

`docs/` holds only user-facing pages, which the site is built from. Notes on
working on the code go in `dev/`.

## Build & Test

`.githooks/pre-push` extracts the `clean`, `build` and `test` blocks below and
runs them verbatim, in a fresh worktree of the pushed commit. Without a `build`
block a push runs **no local CI at all, silently**: never rename or drop one.

```clean
rm -rf build
```

```build
cmake -B build $(command -v ninja >/dev/null && echo -G Ninja) && cmake --build build -j"$(nproc 2>/dev/null || echo "${OMP_NUM_THREADS:-}" | cut -d, -f1 | grep -x '[1-9][0-9]*' || getconf _NPROCESSORS_ONLN)"
```

```test
ctest --test-dir build --output-on-failure -j"$(nproc 2>/dev/null || echo "${OMP_NUM_THREADS:-}" | cut -d, -f1 | grep -x '[1-9][0-9]*' || getconf _NPROCESSORS_ONLN)"
```

pre-push counts these Markdown paths (one regex a line) as code, since
`docs_build` builds the site from them:

```ci-code
^README\.md$
^docs/
```

A `build/` configured with another generator makes the `build` block abort with
"generator does not match": run the `clean` block first.

## Working rules

- **Linux first.** The code must be right on Linux. A macOS-only failure gets a
  small portable fix, and there is no Windows work.
- **Wording.** Say "s-t path" or "resource-constrained shortest path". Never
  "commodity", unless the problem really is multi-commodity.
- Be terse: no preamble, no filler.
- Follow the agreed plan. To change it, stop and say so, and say when an
  approach is not working. No TODO placeholders or stubs unless asked.
- Implementing from a paper or reference code, match it exactly: no early
  exits, iteration limits, size caps or shortcuts that change behaviour, no
  simplified edge cases, heuristic approximations only when asked. When in
  doubt, be faithful and let tests decide.
- Performance matters: most of this code is solver hot paths. Profile before
  micro-optimizing, but don't trade throughput for tidiness. Watch allocations,
  copies and asymptotics in the labeling and dominance loops.
- On a complexity warning, split along real responsibilities, not mechanically.
  Where the domain makes a function complex, say so in a comment.
- Check that a function, flag or option exists before you use it.
- Issues are GitHub Issues through `gh` (HTTPS remotes), written to be picked
  up cold: self-contained, no local paths. Fix something small inline rather
  than filing it.
- When a better instruction would have prevented a mistake, fix it in the same
  commit: in `AGENTS.md` if it holds for every task, else in the page for that
  work. Keep `AGENTS.md` under 10,000 bytes, and leave the comment lines at its
  top in place: tools read them.

## Code

- C++23: use `std::expected`, concepts, ranges and `constexpr`. `#pragma once`;
  minimal includes in headers, forward-declare where possible. `.clang-format`
  and `.clang-tidy` enforce the style and the naming. Prefer the paper's symbol
  (`L`, `P`/`D`, `N`/`W`/`A`), so the code can be checked against the paper.
- `include/bgspprc/bucket_graph.h`, the engine, is about 8,800 lines: search for
  the symbol and read the slice, with your tool's built-in search rather than a
  shelled-out `grep` where it has one. The comments at its functions and members
  state their invariants: read them before you change one.
- `executor.h` and `problem_view.h` are copies of a contract shared with other
  repositories. Never change a signature or a field in this copy alone.
- **What a solve proves.** A `Solver` starts at `Stage::Heuristic1`, whose empty
  result proves nothing: a test or benchmark that needs a proven result calls
  `set_stage(Stage::Exact)`. A proof holds only for the costs and `theta` it was
  made at. After changing a resource through `resource<R>()` or borrowed data,
  call `update_arc_costs()` or `resources_changed()`.
- **Dominance** compares `q` exactly, never within `EPS`, and cost within
  `cost_slack()`. The bidirectional join keeps `EPS` on `q`, and so does every
  window check: ask `over_window()` or `under_window()`, never a strict compare.
- Never `CHECK` or `REQUIRE` in a task that may run on a worker thread: Catch2's
  assertions are not thread-safe.

## Working Through Issues

Take issues in the order given, one at a time. If one is not clear, plan in a
comment on it, never in git. Implement, gate, commit, then have one cold
reviewer read the commits. Fix, gate, commit and review again with a fresh one,
at most two rounds: the fix after the second is only confirmed, by that round's
reviewer. What is real but out of scope becomes its own issue, a nit does not.
Record the receipt, push, close the issue.

## Gates and review

The git hooks in `.githooks/` are the whole gate: no test runs on GitHub when
you push. These traps pass without an error:

- A fresh clone is ungated until `cmake -B build` sets `core.hooksPath`.
- The lint, the Python suite and the docs checks are ctest tests only where
  configure finds their tools at the pinned version. Otherwise it warns and
  drops them, and the push goes through unchecked. Read the configure warnings
  before you trust a green run.

The rules:

- **After a header change, run the whole lint before you push**:
  `ctest --test-dir build -L lint -j4`. pre-push runs it too, but a finding
  there costs you the whole gate.
- **Review receipt.** A change is reviewed as commits before it lands, never as
  uncommitted changes. pre-push refuses a HEAD without a receipt, and a new
  commit needs its own. On a clean tree:

  ```sh
  git update-ref "refs/reviews/$(git rev-parse HEAD)" HEAD
  git push --atomic origin HEAD "refs/reviews/$(git rev-parse HEAD)"
  ```

- **Never `--no-verify`** unless explicitly asked: nothing else would catch it.
  Fix the cause, or change the hook deliberately and commit that.
- **Fix a finding, don't silence it**, a type error too. Never bump a tool pin
  in this repository alone.
- **Commits** follow Conventional Commits, with a subject of at most 72
  characters. Say why, not what.
- **Linear history.** Commit to `main` and push when the gate passes. A feature
  branch is optional: cut from an up-to-date `main`, never from another feature
  branch, short-lived, landed by rebase or squash.
