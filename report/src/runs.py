"""Console runs used by the report: data/console/runs/<id>/, listed in report/src/manifest.json
(written by submit_runs.py when the runs were queued through the console's API)."""
import json
from functools import lru_cache
from pathlib import Path

import numpy as np

from figstyle import ROOT

HERE = Path(__file__).resolve().parent
RUNS = ROOT / "data" / "console" / "runs"
MAN = json.loads((HERE / "manifest.json").read_text())


def rid(name):
    return MAN["runs"][name]


@lru_cache(maxsize=None)
def npz(run_id):
    d = np.load(RUNS / run_id / "result.npz")
    return {k: d[k] for k in d.files}


@lru_cache(maxsize=None)
def result(run_id):
    return json.loads((RUNS / run_id / "result.json").read_text())


def summary(run_id):
    return json.loads((RUNS / run_id / "status.json").read_text()).get("summary") or {}


def state(run_id):
    return json.loads((RUNS / run_id / "status.json").read_text())


def run(name):
    return npz(rid(name))


def sweep(name):
    s = MAN["sweeps"][name]
    return s["values"], s["ids"]
