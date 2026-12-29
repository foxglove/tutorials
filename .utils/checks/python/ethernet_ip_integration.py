"""Runs the simulated plant from the tutorial and reads every tag from it."""

import signal
import subprocess
import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect

example = copy_example("foxglove_sdk/ethernet_ip_integration")


def start(folder: str, script: str) -> subprocess.Popen:
    log = open(example / f"{script}.log", "w", encoding="utf-8")
    return subprocess.Popen([sys.executable, "-u", script], cwd=example / folder, stdout=log, stderr=subprocess.STDOUT)


server = start("server", "eip_server.py")
time.sleep(5)
plant = start("server", "run_plant.py")
time.sleep(3)
bridge = start(".", "foxglove_eip_bridge.py")
time.sleep(10)
expect([p.poll() for p in (server, plant, bridge)], [None] * 3, "server, plant and bridge still run")
bridge.send_signal(signal.SIGINT)
bridge.wait(20)
plant.kill()
server.kill()

for name in ("run_plant.py", "foxglove_eip_bridge.py"):
    print(f"--- {name}\n" + (example / f"{name}.log").read_text(encoding="utf-8")[-1500:])
log = (example / "foxglove_eip_bridge.py.log").read_text(encoding="utf-8")
expect([line for line in log.splitlines() if "Failed" in line or "rror" in line], [], "errors from the bridge")
expect("rror" in (example / "run_plant.py.log").read_text(encoding="utf-8"), False, "errors from the plant")

counts = count_messages(next(example.glob("foxglove_eip_bridge_*.mcap")))
expect(len(counts), 35, "tags in the recording")
expect(min(counts.values()) >= 3, True, "several values of every tag")
