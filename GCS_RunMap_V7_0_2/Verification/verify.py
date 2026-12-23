"""Windows host-only verification, no flashing or serial devices."""
from pathlib import Path
import subprocess
import sys

here = Path(__file__).resolve().parent
for suite in ("build", "accept702", "recovery702", "station702", "edge702", "point702", "endpoint702", "workfix702", "feedback702", "protocol", "ops_screen", "stations_test", "home_wire", "home_timing", "clawtests",
              "checks", "extra", "speed_trial", "qrtests", "test_plan", "test_radar", "v614", "ring_screen"):
    print("\n---", suite, "---", flush=True)
    subprocess.run([sys.executable, "-B", "-X", "utf8", str(here / (suite + ".py"))],
                   cwd=here, check=True)
print("PASS Windows host suite. Emulated sensors, actuators and clocks only.")
