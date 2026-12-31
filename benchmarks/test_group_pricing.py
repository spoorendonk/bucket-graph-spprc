"""group_pricing.py's groups, on made-up files."""

import csv
import json
from pathlib import Path

import pytest
from group_pricing import group_of, main


def test_group_of() -> None:
    assert group_of("none", 0) == "no cuts"
    assert group_of("vertex", 200) == "vertex, 1–200"
    assert group_of("vertex", 201) == "vertex, 201–400"
    assert group_of("arc", 401) == "arc, over 400"
    with pytest.raises(ValueError, match="mixed"):
        group_of("mixed", 1)


def _run(tmp_path: Path, status: str = "OK") -> list[str]:
    (tmp_path / "instances").mkdir()
    files = [("a.json", "none", 0, 0.99), ("b.json", "arc", 5, 1.99), ("c.json", "arc", 9, 1.99)]
    entries = []
    for name, memory, cuts, seconds in files:
        entries.append({"id": name[0], "name": name, "memory": memory, "cuts": cuts})
        text = json.dumps({"reference": {"time_seconds": seconds}})
        (tmp_path / "instances" / name).write_text(text)
    (tmp_path / "files.json").write_text(json.dumps(entries))
    lines = ["instance,status,cost,time_s,solve_s,peak_kib"]
    lines += [f"{n[0]},{status},-1,0.99,0.49,2048" for n, *_ in files]
    (tmp_path / "rows.csv").write_text("\n".join(lines) + "\n")
    data = ["--data", str(tmp_path), "--manifest", str(tmp_path / "files.json")]
    return [str(tmp_path / "rows.csv"), *data]


def test_every_file_is_in_one_group(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert main(_run(tmp_path)) == 0
    out = capsys.readouterr().out
    rows = {r["group"]: r for r in csv.DictReader(out.splitlines())}
    assert {k: r["files"] for k, r in rows.items()} == {
        "all": "3",
        "no cuts": "1",
        "arc, 1–200": "2",
    }
    # Shifted by 0.01 s: 2.00 over 1.00, and over 0.50 for the solve alone.
    assert (rows["arc, 1–200"]["ratio"], rows["arc, 1–200"]["ratio_solve"]) == ("2.0000", "4.0000")
    assert rows["no cuts"]["peak_mib_max"] == "2"
    assert "a.json" not in out


def test_an_unsolved_file_is_refused(tmp_path: Path, capsys: pytest.CaptureFixture[str]) -> None:
    assert main(_run(tmp_path, "TIMEOUT")) == 1
    assert "3 files not solved" in capsys.readouterr().err
