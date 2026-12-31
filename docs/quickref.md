# Quick reference

How to call bucket-graph-spprc, as a command or a library, and what it prints.

## Terminal

```bash
# Build the CLI, ./build/bgspprc-solve, from a clone
git clone https://github.com/spoorendonk/bucket-graph-spprc.git && cd bucket-graph-spprc
cmake -B build && cmake --build build

# Solve a file, with ng sets of size 8
./build/bgspprc-solve --ng 8 tests/fixtures/spprclib/B-n45-k6-54.sppcc
# The same, labelling in one direction: for CVRP pricing (.sppcc, .vrp) with
# symmetric distances
./build/bgspprc-solve --ng 8 --symmetric tests/fixtures/spprclib/B-n45-k6-54.sppcc
# Solve a directory's own instance files, not its subdirectories
./build/bgspprc-solve DIR
# CSV output: a header, then one row per instance
./build/bgspprc-solve --csv FILE...
# Convert to .sppg instead of solving
./build/bgspprc-solve --write-sppg DIR FILE...
# Write each .sppcc or .vrp file's ng sets instead of solving
./build/bgspprc-solve --write-ng DIR --ng 8 FILE...

# Every option and its default (on stdout; also the Options page)
./build/bgspprc-solve --help
# The version and the build's git hash
./build/bgspprc-solve --version

# Check the tables on the README and the Results page against the committed CSVs
python3 benchmarks/compute_means.py --check README.md docs/results.md
```

- **Output** on stdout, per instance: name, type, vertices, arcs, θ, best
  reduced cost, paths, wall clock; then the best path's vertices. Banner,
  warnings and errors go to stderr; a failed file does not stop the others.
- **Exit status** 0 when every file is solved or converted (also none,
  `--help`, `--version`); 1 on a bad option, no `<path>` argument, or a file
  or output directory that fails.

## C++

Link the target `bgspprc`: the [C++ reference](cpp.md#using-it-from-cmake) has
the CMake file and an example.

Reference: [C++](cpp.md); all the docs as text:
<https://spoorendonk.dk/bucket-graph-spprc/llms.txt>,
<https://spoorendonk.dk/bucket-graph-spprc/llms-full.txt>.
