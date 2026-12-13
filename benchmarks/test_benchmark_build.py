"""BGSPPRC_BENCHMARK_BUILD gives both CLIs the benchmark flags (#283). Configures
the project and reads the lines it would run; builds nothing."""

import shutil
import subprocess
from pathlib import Path

import pytest
from build_record import main

ROOT = Path(__file__).parent.parent


@pytest.mark.skipif(shutil.which("cmake") is None, reason="needs cmake")
def test_the_option_gives_both_clis_the_flags(tmp_path: Path) -> None:
    build = tmp_path / "build"
    # CXX, which ctest sets to its own build's compiler, picks the compiler.
    cmd = ["cmake", "-S", str(ROOT), "-B", str(build), "-DBGSPPRC_BENCHMARK_BUILD=ON"]
    cmd += [f"-DBGSPPRC_{o}=OFF" for o in ("BUILD_TESTS", "BUILD_EXAMPLES", "INSTALL_GIT_HOOKS")]
    res = subprocess.run(cmd, capture_output=True, text=True)
    if res.returncode != 0 and "BGSPPRC_BENCHMARK_BUILD needs" in res.stderr:
        pytest.skip("this compiler lacks -march=native or link-time optimization")
    assert res.returncode == 0, res.stdout + res.stderr
    out = tmp_path / "r.build.txt"
    status = main([str(out), str(build), "bgspprc-solve", "bgspprc-solve-nosimd"])
    assert status == 0, out.read_text()
