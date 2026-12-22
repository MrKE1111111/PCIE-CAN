"""Exercise only --check-rt, including rejection, without PCI initialization."""
import os
from pathlib import Path
import subprocess
import sys

binary = str(Path(sys.argv[1]).resolve())
root = Path(__file__).resolve().parents[1]
environment = dict(os.environ)
for name in ("BXI_PCI_RX_CPU", "BXI_HW_CONTROL_CPU", "BXI_HW_CONTROL_RT_PRIO", "BXI_HW_MLOCK"):
    environment.pop(name, None)


def probe(extra, success):
    result = subprocess.run([binary, "--check-rt"], cwd=root,
                            env=dict(environment, **extra), text=True, capture_output=True, timeout=10)
    assert (result.returncode == 0) == success, result.stdout + result.stderr
    if success:
        assert "PCI/CAN not initialized" in result.stdout
        assert "check_rt: passed" in result.stdout
    else:
        assert "rt_config:" in result.stderr or "check_rt: failed:" in result.stderr
    return result.stdout


probe({}, True)
cpu = min(os.sched_getaffinity(0))
output = probe({"BXI_HW_CONTROL_CPU": str(cpu)}, True)
assert f"affinity_cpu={cpu}" in output
probe({"BXI_HW_CONTROL_CPU": "bad"}, False)
probe({"BXI_HW_CONTROL_RT_PRIO": "10"}, False)
probe({"BXI_HW_CONTROL_CPU": "999"}, False)
print("check-rt CLI: defaults, affinity and invalid configuration passed; no hardware")
