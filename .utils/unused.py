"""Lists settings in the file that a running node never declared."""
import sys, yaml, subprocess, os
from concurrent.futures import ThreadPoolExecutor
f = yaml.safe_load(open(sys.argv[1]))
def flat(d, p=""):
    for k, v in d.items():
        if isinstance(v, dict): yield from flat(v, p + k + ".")
        else: yield p + k, v
nodes = {}
for n, v in f.items():
    if "ros__parameters" in v: nodes["/" + n] = v["ros__parameters"]
    else:
        for m, w in v.items(): nodes[f"/{n}/{m}"] = w["ros__parameters"]
def check(n):
    r = subprocess.run(["ros2", "param", "dump", n], capture_output=True, text=True, timeout=25)
    try: d = yaml.safe_load(r.stdout); live = dict(flat(next(iter(d.values()))["ros__parameters"]))
    except Exception: return n, "not running"
    want = dict(flat(nodes[n]))
    return n, {"never declared": [k for k in want if k not in live], "different": {k: (want[k], live[k]) for k in want if k in live and live[k] != want[k]}}
with ThreadPoolExecutor(3) as e:
    for n, r in e.map(check, nodes): print("  ", n, r)
