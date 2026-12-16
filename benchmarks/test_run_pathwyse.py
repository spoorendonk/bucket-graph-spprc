"""Tests for run_pathwyse.sh on a fake PathWyse: a run with RUN_PREFIX unset
solves on every bash it can meet, macOS's /bin/bash 3.2 included, where an
empty array expanded under `set -u` is an unbound variable (#158)."""

import csv
import os
import shutil
import subprocess
import textwrap
from pathlib import Path

import pytest
from measure import gnu_time

SCRIPT = Path(__file__).parent / "run_pathwyse.sh"

# A stand-in for PathWyse: it needs the settings file run_pathwyse.sh writes
# into its working directory, and prints both releases' result lines.
FAKE_PATHWYSE = """#!/usr/bin/env bash
[[ -f pathwyse.set && -f "$1" ]] || exit 7
echo "Obj: -12"
echo "global time: 0.5"
echo "PWBucket Time : 0.5"
"""

# The line 1.1.0's timer patch adds.
TIMER_LINE = 'echo "Setup and solve time            : 0.625"\n'

# A stand-in for `bgspprc-solve --write-ng DIR --ng K FILE`, which takes no
# .graph either.
FAKE_SOLVE = """#!/usr/bin/env bash
[[ "$5" != *.graph ]] || exit 1
f="$(basename "$5")"
echo "0,1" > "$2/${f%.*}.ng$4.csv"
"""

SPPCC = textwrap.dedent("""\
    NAME : tiny
    TYPE : SPPCC
    DIMENSION : 3
    CAPACITY : 100
    EDGE_WEIGHT_TYPE : EXPLICIT
    EDGE_WEIGHT_FORMAT : FULL_MATRIX
    EDGE_WEIGHT_SECTION
    0 10 20
    10 0 15
    20 15 0
    NODE_WEIGHT_SECTION
    -5 -3 -7
    DEMAND_SECTION
    1 0
    2 10
    3 20
""")


GRAPH = textwrap.dedent("""\
    p tiny 3 2 8
    v 0 0 100 0 50
    v 1 0 100 1 50
    v 2 0 100 0 50
    e 0 0 1 -1.5 1
    e 1 1 2 0.25 1
    n 1 0
""")

OLD_HEADER = "instance,set,ng,algo,parallel,status,cost,time_s,cost_scale,timestamp"
OLD_ROW = "kept,roberti,8,PWBucket,1,OK,-1.000000,0.5,1,t"
# Before wall_s and peak_kib (#282), setup_solve_s (#283) and first_resource (#291).
TIMER_HEADER = OLD_HEADER + ",wall_s,peak_kib,setup_solve_s"
OLD_CSVS = [
    (OLD_HEADER, OLD_ROW),
    (OLD_HEADER + ",wall_s,peak_kib", OLD_ROW + ",0.7,"),
    (TIMER_HEADER, OLD_ROW + ",0.7,,0.6"),
]
HEADER = TIMER_HEADER + ",first_resource"


def _bashes() -> list[str]:
    """Every distinct bash here: the one on PATH and /bin/bash (3.2 on macOS)."""
    found: dict[str, str] = {}
    for b in (shutil.which("bash"), "/bin/bash"):
        if b and os.access(b, os.X_OK):
            found.setdefault(os.path.realpath(b), b)
    return list(found.values())


pytestmark = pytest.mark.skipif(
    not _bashes() or shutil.which("timeout") is None,
    reason="run_pathwyse.sh needs bash and timeout",
)


def _exe(path: Path, body: str) -> Path:
    path.write_text(body)
    path.chmod(0o755)
    return path


def _run(
    tmp_path: Path,
    bash: str,
    version: str,
    pathwyse: str,
    old_csv: str | None = None,
    instances: Path | None = None,
    args: tuple[str, ...] = (),
) -> tuple[subprocess.CompletedProcess[str], Path]:
    """run_pathwyse.sh --skip-build on one instance and a given PathWyse."""
    pw_dir = tmp_path / "pathwyse"
    (pw_dir / "bin").mkdir(parents=True, exist_ok=True)
    _exe(pw_dir / "bin" / "pathwyse", pathwyse)
    if instances is None:
        instances = tmp_path / "spprclib"
        instances.mkdir()
        (instances / "tiny.sppcc").write_text(SPPCC)
    out = tmp_path / "pathwyse.csv"
    if old_csv is not None:
        out.write_text(old_csv)
    env = {
        "PATH": os.environ.get("PATH", "/usr/bin:/bin"),
        "TMPDIR": str(tmp_path),
        "PATHWYSE_DIR": str(pw_dir),
        "PATHWYSE_CSV": str(out),
        "PATHWYSE_CONVERTED_DIR": "converted",  # relative to cwd, not to RUN_DIR
        "SOLVE": str(_exe(tmp_path / "solve", FAKE_SOLVE)),
    }
    res = subprocess.run(
        [bash, str(SCRIPT), "--pathwyse", version, "--skip-build", *args, str(instances)],
        env=env,
        cwd=tmp_path,
        capture_output=True,
        text=True,
    )
    return res, out


@pytest.mark.parametrize("bash", _bashes())
@pytest.mark.parametrize("version", ["0.2.0", "1.0", "1.1.0"])  # 1.0: 0.2.0's old name
def test_solves_with_run_prefix_unset(tmp_path: Path, bash: str, version: str) -> None:
    res, out = _run(tmp_path, bash, version, FAKE_PATHWYSE + TIMER_LINE)
    assert res.returncode == 0, res.stdout + res.stderr
    assert "unbound variable" not in res.stderr
    assert ("--pathwyse 1.0 is deprecated" in res.stderr) == (version == "1.0")
    with open(out) as f:
        rows = list(csv.DictReader(f))
    assert len(rows) == 1
    row = rows[0]
    assert (row["instance"], row["set"], row["cost"], row["time_s"]) == (
        "tiny",
        "spprclib",
        "-12.000000",
        "0.5",
    )
    if version == "1.1.0":
        assert row["status"] == "OK"
        assert float(row["wall_s"]) > 0
        assert row["peak_kib"].isdigit() == (gnu_time() is not None)
        assert row["setup_solve_s"] == "0.625"
        assert "prints no setup-and-solve time" not in res.stderr
    else:
        assert "status" not in row  # 0.2.0's columns, under either name
        assert "wall_s" not in row


@pytest.mark.parametrize(("header", "row"), OLD_CSVS)
def test_older_csv_gets_the_new_columns(tmp_path: Path, header: str, row: str) -> None:
    res, out = _run(
        tmp_path, _bashes()[0], "1.1.0", FAKE_PATHWYSE + TIMER_LINE, f"{header}\n{row}\n"
    )
    assert res.returncode == 0, res.stdout + res.stderr
    lines = out.read_text().splitlines()
    assert lines[0] == HEADER
    assert lines[1] == row + "," * (HEADER.count(",") - header.count(","))
    assert len(lines) == 3


def test_graph_gets_its_own_ng_sets(tmp_path: Path) -> None:
    """rcspp on 1.1.0 (#284): the sets come from convert_to_pathwyse.py, the file's
    own with each vertex in its row, and the row has every column."""
    ng8 = tmp_path / "ng8"
    ng8.mkdir()
    (ng8 / "tiny.graph").write_text(GRAPH)
    sets = tmp_path / "sets"
    keep = f"cat \"$(sed -n 's/.*set_path = //p' pathwyse.set)\" > {sets}\n"
    res, out = _run(
        tmp_path, _bashes()[0], "1.1.0", FAKE_PATHWYSE + TIMER_LINE + keep, instances=ng8
    )
    assert res.returncode == 0, res.stdout + res.stderr
    assert sets.read_text() == "1,0,0\n1,1,0\n0,0,1\n"
    with open(out) as f:
        (row,) = csv.DictReader(f)
    assert (row["instance"], row["set"], row["ng"], row["status"]) == ("tiny", "ng8", "8", "OK")
    assert (row["cost"], row["cost_scale"]) == ("-0.000012", "1000000")
    assert row["setup_solve_s"] == "0.625"
    assert float(row["wall_s"]) > 0
    assert row["peak_kib"].isdigit() == (gnu_time() is not None)


@pytest.mark.parametrize("version", ["0.2.0", "1.1.0"])
def test_graph_resource_order(tmp_path: Path, version: str) -> None:
    """Time first unless told otherwise (#291): in the file PathWyse reads and
    in the row, and no CSV gets rows of both."""
    ng8 = tmp_path / "ng8"
    ng8.mkdir()
    (ng8 / "tiny.graph").write_text(GRAPH)
    keep = f'grep -A1 RES_TYPE "$1" > {tmp_path / "type"}\n'
    append = ("--append",) if version == "0.2.0" else ()

    def run(*args: str, old_csv: str | None = None) -> tuple[int, str, list[str]]:
        res, out = _run(
            tmp_path, _bashes()[0], version, FAKE_PATHWYSE + keep, old_csv, ng8, (*append, *args)
        )
        with open(out) as f:
            return res.returncode, res.stderr, [r["first_resource"] for r in csv.DictReader(f)]

    assert run()[::2] == (0, ["time"])
    assert (tmp_path / "type").read_text() == "RES_TYPE\n0 TW\n"
    rc, err, orders = run("--first-resource", "capacity")
    assert (rc, orders) == (1, ["time"]) and "another resource first than capacity" in err
    (tmp_path / "pathwyse.csv").unlink()
    assert run("--first-resource", "capacity")[::2] == (0, ["capacity"])
    assert (tmp_path / "type").read_text() == "RES_TYPE\n0 CAP\n"
    # Rows from before the column had capacity first.
    old = (OLD_HEADER, OLD_ROW.replace("roberti", "ng8"))
    if version == "0.2.0":
        old = ("instance,set,ng,cost,time_s,cost_scale,timestamp", "kept,ng8,8,-1.0,0.5,1,t")
    rc, err, orders = run(old_csv="\n".join(old) + "\n")
    assert (rc, orders) == (1, ["capacity"]) and "another resource first than time" in err


@pytest.mark.parametrize(("args", "dssr"), [((), "off"), (("--elementary",), "standard")])
def test_elementary_turns_dssr_on(tmp_path: Path, args: tuple[str, ...], dssr: str) -> None:
    """--elementary (#307) runs DSSR over the ng relaxation, and only then."""
    keep = f"cp pathwyse.set {tmp_path / 'kept.set'}\n"
    res, out = _run(tmp_path, _bashes()[0], "1.1.0", FAKE_PATHWYSE + TIMER_LINE + keep, args=args)
    assert res.returncode == 0, res.stdout + res.stderr
    settings = (tmp_path / "kept.set").read_text().splitlines()
    assert f"algo/default/dssr = {dssr}" in settings
    assert "algo/default/ng = standard" in settings
    with open(out) as f:
        (row,) = csv.DictReader(f)
    assert (row["status"], row["ng"]) == ("OK", "8")


def test_elementary_is_for_1_1_0() -> None:
    res = subprocess.run(
        [_bashes()[0], str(SCRIPT), "--pathwyse", "0.2.0", "--elementary"],
        capture_output=True,
        text=True,
    )
    assert res.returncode == 1
    assert "Error: --elementary is for --pathwyse 1.1.0" in res.stderr


def test_pathwyse_without_the_timer_patch(tmp_path: Path) -> None:
    """A stock build under --skip-build still runs, and says what it lacks."""
    res, out = _run(tmp_path, _bashes()[0], "1.1.0", FAKE_PATHWYSE)
    assert res.returncode == 0, res.stdout + res.stderr
    assert res.stderr.count("prints no setup-and-solve time") == 1
    with open(out) as f:
        (row,) = csv.DictReader(f)
    assert (row["status"], row["time_s"], row["setup_solve_s"]) == ("OK", "0.5", "")


# Stand-ins for the tools of a PathWyse build: cmake takes its flags as given,
# link-time optimization unless NO_LTO is set, and "builds" FAKE_PATHWYSE.
FAKE_GIT = '#!/usr/bin/env bash\n[[ $1 != clone ]] || mkdir -p "$3"\n'
FAKE_PATCH = '#!/usr/bin/env bash\ncat >> "$LOG.patch"\n'
FAKE_CMAKE = """#!/usr/bin/env bash
if [[ $1 == --build ]]; then
  mkdir -p "$2/../bin"
  cp "$FAKE_PATHWYSE" "$2/../bin/pathwyse"
  exit
fi
cxx="${CXX:-c++}" flags=""
for a in "$@"; do
  case "$a" in
    -DCMAKE_CXX_COMPILER=*) cxx="${a#*=}" ;;
    -DCMAKE_CXX_FLAGS_RELEASE=*) flags+=" ${a#*=}" ;;
    -DCMAKE_INTERPROCEDURAL_OPTIMIZATION=ON) [[ -n "${NO_LTO:-}" ]] || flags+=" -flto" ;;
  esac
done
echo "CMAKE_CXX_COMPILER:FILEPATH=$cxx" > "$2/CMakeCache.txt"
sep="["
for t in pathwyse_core pathwyse; do
  mkdir -p "$2/CMakeFiles/$t.dir"
  echo "$cxx$flags x.o -o $t" > "$2/CMakeFiles/$t.dir/link.txt"
  echo "$sep{\\"command\\": \\"$cxx$flags -o CMakeFiles/$t.dir/x.o -c x.cpp\\"}"
  sep=","
done > "$2/compile_commands.json"
echo "]" >> "$2/compile_commands.json"
"""


@pytest.mark.parametrize("bash", _bashes())
@pytest.mark.parametrize(
    "case",
    ["solve's compiler", "CXX", "no link-time optimization", "--build flags", "--build released"],
)
def test_build_takes_the_benchmark_flags(tmp_path: Path, bash: str, case: str) -> None:
    tools = tmp_path / "tools"
    tools.mkdir()
    for name, body in (("git", FAKE_GIT), ("patch", FAKE_PATCH), ("cmake", FAKE_CMAKE)):
        _exe(tools / name, body)
    solver_cxx = _exe(tmp_path / "solver-c++", "#!/bin/sh\necho solver 1.0\n")
    user_cxx = _exe(tmp_path / "user-c++", "#!/bin/sh\necho user 1.0\n")
    (tmp_path / "CMakeCache.txt").write_text(f"CMAKE_CXX_COMPILER:FILEPATH={solver_cxx}\n")
    instances = tmp_path / "spprclib"
    instances.mkdir()
    (instances / "tiny.sppcc").write_text(SPPCC)
    out = tmp_path / "pathwyse.csv"
    env = {
        "PATH": f"{tools}:{os.environ.get('PATH', '/usr/bin:/bin')}",
        "TMPDIR": str(tmp_path),
        "LOG": str(tmp_path / "log"),
        "FAKE_PATHWYSE": str(_exe(tmp_path / "fake", FAKE_PATHWYSE + TIMER_LINE)),
        "PATHWYSE_DIR": str(tmp_path / "pathwyse"),
        "PATHWYSE_CSV": str(out),
        "PATHWYSE_CONVERTED_DIR": str(tmp_path / "converted"),
        "SOLVE": str(_exe(tmp_path / "solve", FAKE_SOLVE)),
    }
    if case == "CXX":
        env["CXX"] = str(user_cxx)
    if case == "no link-time optimization":
        env["NO_LTO"] = "1"
    res = subprocess.run(
        [bash, str(SCRIPT), *(case.split() if case.startswith("--") else ()), str(instances)],
        env=env,
        cwd=tmp_path,
        capture_output=True,
        text=True,
    )
    patch_log = tmp_path / "log.patch"
    if case.startswith("--build"):
        assert not patch_log.exists()
    else:
        assert "Setup and solve time" in patch_log.read_text()
    record = out.with_suffix(".build.txt").read_text()
    if case == "no link-time optimization":
        assert res.returncode == 1, res.stdout + res.stderr
        assert "lacks -flto" in record
        assert not out.exists()  # no row from such a build
        return
    assert res.returncode == 0, res.stdout + res.stderr
    if case == "--build released":  # its own flags, recorded, and no reason to fail
        assert "benchmark flags: compile pathwyse_core lacks -O3" in record
    else:
        assert record.endswith("benchmark flags: yes\n")
    assert f": {'user' if case == 'CXX' else 'solver'} 1.0\n" in record
    assert len(out.read_text().splitlines()) == 2


@pytest.mark.parametrize(
    "args", [["--build", "fast"], ["--pathwyse", "0.2.0", "--build", "released"]]
)
def test_build_names_are_checked(args: list[str]) -> None:
    res = subprocess.run([_bashes()[0], str(SCRIPT), *args], capture_output=True, text=True)
    assert res.returncode == 1
    assert "Error: --build" in res.stderr
