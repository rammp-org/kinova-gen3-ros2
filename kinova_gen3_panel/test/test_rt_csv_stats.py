import json
import subprocess
import sys
import time
from pathlib import Path

SCRIPTS = Path(__file__).resolve().parents[1] / "scripts"
STATS = SCRIPTS / "rt_csv_stats.py"
HEADER = "cycle_index,wake_jitter_ns,comm_ns,compute_ns,cycle_ns,flags\n"


def _csv(tmp_path):
    # 1000 rows: cycle_ns = (i+1)*1000, jitter = (i+1)*100; two overruns.
    flags = {4: 1, 6: 1 | 8, 8: 2}
    rows = [
        f"{i},{(i + 1) * 100},10,10,{(i + 1) * 1000},{flags.get(i, 0)}\n"
        for i in range(1000)
    ]
    p = tmp_path / "rt.csv"
    p.write_text(HEADER + "".join(rows))
    return p


def _run(*args):
    out = subprocess.run(
        [sys.executable, str(STATS), *args], capture_output=True, text=True, check=True
    )
    return out.stdout


def test_json_exact_values(tmp_path):
    d = json.loads(_run("--json", str(_csv(tmp_path))))
    assert d["cycle_us"] == {
        "count": 1000,
        "p50": 500.0,
        "p99": 990.0,
        "p99.9": 999.0,
        "max": 1000.0,
    }
    assert d["wake_jitter_us"] == {
        "count": 1000,
        "p50": 50.0,
        "p99": 99.0,
        "p99.9": 99.9,
        "max": 100.0,
    }
    assert d["overruns"] == 2
    assert d["fault"] == 1
    assert d["comm_timeout"] == 0
    assert d["contact"] == 1


def test_skip_seconds(tmp_path):
    d = json.loads(_run("--json", "--skip-s", "0.5", str(_csv(tmp_path))))
    assert d["cycle_us"]["count"] == 500
    assert d["overruns"] == 0


def test_text_output(tmp_path):
    out = _run(str(_csv(tmp_path)))
    assert "cycle_ns" in out and "990.0" in out and "overruns: 2" in out


def test_measure_cpu_prints_mean():
    sleeper = subprocess.Popen(["sleep", "5"])
    try:
        t = time.time()
        out = subprocess.run(
            [str(SCRIPTS / "measure_cpu.sh"), str(sleeper.pid), "2"],
            capture_output=True,
            text=True,
            check=True,
        ).stdout
        assert time.time() - t < 4.5
        assert "mean" in out and "max" in out
    finally:
        sleeper.kill()
