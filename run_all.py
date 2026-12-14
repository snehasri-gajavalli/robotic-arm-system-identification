"""Run the whole project: tests, 3 scenarios, figures, MATLAB cross-check.

Usage:  python run_all.py
"""
import os
import shutil
import subprocess
import sys

HERE = os.path.dirname(os.path.abspath(__file__))
PY = [sys.executable, "-u"]

SCENARIOS = [
    ("matched", ["--stribeck", "0"]),
    ("stribeck_0.5", ["--stribeck", "0.5"]),
    ("stribeck_0.05_valgain_0.3", ["--stribeck", "0.05", "--valid-gain-scale", "0.3"]),
]


def run(title, cmd, cwd=HERE):
    print(f"\n{'=' * 70}\n{title}\n{'=' * 70}", flush=True)
    subprocess.check_call(cmd, cwd=cwd)


if __name__ == "__main__":
    run("Consistency tests", PY + ["tests.py"])
    for name, flags in SCENARIOS:
        run(f"Scenario {name}: 30 experiments (takes a few minutes)", PY + ["run_experiments.py"] + flags)
        run(f"Figures for {name}", PY + ["plot_results.py", f"results/{name}"])
    run("Export reference run", PY + ["export_reference.py"])
    matlab = shutil.which("matlab")
    if matlab:
        run("MATLAB cross-check", [matlab, "-batch", "validate_dynamics"], cwd=os.path.join(HERE, "matlab"))
    else:
        print("\nMATLAB not found: cross-check skipped")
    print("\nALL DONE")
