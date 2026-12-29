"""Converts five made-up lidar sweeps that have the columns of the Argoverse 2 files."""

import sys
import tempfile
from pathlib import Path

import numpy as np
import pandas as pd

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

example = copy_example("datasets/foxglove_av2_tutorial")
dataset = Path(tempfile.mkdtemp())
log_id = "00a6ffc1-6ce9-3bc3-a060-6006e9893a1a"
lidar = dataset / log_id / "sensors/lidar"
lidar.mkdir(parents=True)

random = np.random.default_rng(0)
sweeps, points = 5, 1000
for i in range(sweeps):
    sweep = pd.DataFrame(random.normal(0, 20, (points, 3)).astype(np.float16), columns=["x", "y", "z"])
    sweep["intensity"] = random.integers(0, 256, points, dtype=np.uint8)
    sweep["laser_number"] = random.integers(0, 64, points, dtype=np.uint8)
    sweep["offset_ns"] = random.integers(0, 100_000_000, points, dtype=np.int32)
    sweep.to_feather(lidar / f"{315969904359876000 + i * 100_000_000}.feather")

run_script(example / "example.py", replace={'"/home/alp/data/datasets"': repr(str(dataset))})

result = example / f"{log_id}-lidar.mcap"
expect(count_messages(result), {"/LIDAR_TOP": sweeps}, "messages per topic")

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

with open(result, "rb") as f:
    clouds = [m.decoded_message for m in make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages()]
last = np.frombuffer(clouds[-1].data, dtype="<f4").reshape(-1, 3)
expect(bool(np.array_equal(last, sweep[["x", "y", "z"]].to_numpy(np.float32))), True, "points match the sample")
