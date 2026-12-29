"""Runs the ROSCon Spain tutorial on the CSV file that comes with it."""

import csv
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

example = copy_example("foxglove_sdk/rosconesp24_tutorial")
(example / "tutorial.mcap").unlink()  # the result that the repository ships
with open(example / "mcap_example.csv", encoding="utf-8") as f:
    rows = len(list(csv.DictReader(f)))

run_script(example / "mcap_tutorial.py")

expected = {"battery": rows, "speed": rows, "location": rows}
expect(count_messages(example / "tutorial.mcap"), expected, "messages per topic")
