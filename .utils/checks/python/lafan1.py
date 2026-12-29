"""Converts the first frames of the CSV in the repository, with a made-up robot that has the same joints."""

import csv
import itertools
import sys
from pathlib import Path

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, count_messages, expect, run_script

frames = 10
example = copy_example("datasets/lafan1")
(example / "pose_data.mcap").unlink()  # the result that the repository ships
dataset = example / "LAFAN1_Retargeting_Dataset"
urdf = dataset / "robot_description/g1/g1_29dof_rev_1_0.urdf"
urdf.parent.mkdir(parents=True)

with open(example / "joints_labeled.csv", encoding="utf-8") as f:
    lines = list(itertools.islice(f, frames + 1))
(dataset / "joints_labeled.csv").write_text("".join(lines), encoding="utf-8")
joints = next(csv.reader(lines))[8:37]

# The README doesn't say where to get the G1 description, so stand in a robot with the same joint names.
links = ["pelvis"] + [j.replace("_joint", "_link") for j in joints]
parts = [f'<link name="{link}"/>' for link in links]
for joint, link in zip(joints, links[1:]):
    parts.append(
        f'<joint name="{joint}" type="revolute"><parent link="pelvis"/><child link="{link}"/>'
        '<origin xyz="0.1 0 0" rpy="0 0 0"/><axis xyz="0 0 1"/>'
        '<limit lower="-3.2" upper="3.2" effort="1" velocity="1"/></joint>'
    )
urdf.write_text(f'<robot name="g1">{"".join(parts)}</robot>', encoding="utf-8")

run_script(example / "LAFAN1_MCAP_WORKING.py")

expect(count_messages(example / "pose_data.mcap"), {"/tf": frames}, "messages per topic")

from mcap.reader import make_reader
from mcap_protobuf.decoder import DecoderFactory

with open(example / "pose_data.mcap", "rb") as f:
    message = next(make_reader(f, decoder_factories=[DecoderFactory()]).iter_decoded_messages()).decoded_message
expect(sorted(t.child_frame_id for t in message.transforms), sorted(links), "links in /tf")
pelvis = next(t for t in message.transforms if t.child_frame_id == "pelvis")
expect(f"{pelvis.translation.z:.3f}", f"{float(lines[1].split(',')[3]):.3f}", "height of the pelvis")
