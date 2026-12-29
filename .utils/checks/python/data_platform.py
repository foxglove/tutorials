"""Runs the data platform notebook with the Foxglove API replaced by a small made-up recording.

With --image, the cells run in the tutorial's Docker image and use the versions in Pipfile.lock. Without it,
the notebook's own install cell runs first.
"""

import argparse
import subprocess
import sys
from pathlib import Path

import foxglove
import nbformat
from foxglove.channels import LocationFixChannel, SceneUpdateChannel
from foxglove.messages import KeyValuePair, LocationFix, SceneEntity, SceneUpdate
from nbclient import NotebookClient

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, expect

parser = argparse.ArgumentParser()
parser.add_argument("--image")
args = parser.parse_args()

example = copy_example("jupyter_notebooks/data_platform")
example.chmod(0o777)  # the image runs as another user
example.parent.chmod(0o755)

# The notebook reads Protobuf and JSON topics.
start = 1531281600_000_000_000
gps, markers = LocationFixChannel("/gps"), SceneUpdateChannel("/markers/annotations")
with foxglove.open_mcap(example / "sample.mcap"):
    for i in range(20):
        t = start + i * 100_000_000
        gps.log(LocationFix(latitude=1.2992 + i * 1e-4, longitude=103.7801), log_time=t)
        foxglove.log("/imu", {"linear_accel": {"x": 0.1 * i, "y": -0.1 * i}}, log_time=t)
    names = ["car", "car", "car", "adult pedestrian", "bus"]
    entities = [
        SceneEntity(id=str(i), metadata=[KeyValuePair(key="category", value=name)]) for i, name in enumerate(names)
    ]
    markers.log(SceneUpdate(entities=entities), log_time=start)

FAKE_API = """
import requests

SPAN = {"deviceId": "dev_cJEWbnootvtj8e4p", "start": "2018-07-11T04:00:00Z", "end": "2018-07-11T04:00:02Z"}
TOPIC = {"version": "1", "encoding": "protobuf", "schemaEncoding": "protobuf", "schemaName": "foxglove.LocationFix"}
ANSWERS = {
    "/v1/data/coverage": [SPAN, SPAN, {**SPAN, "deviceId": "another device"}],
    "/v1/data/topics": [{"topic": "/gps", **TOPIC}],
    "/v1/data/stream": {"link": "https://sample.invalid/recording"},
}


class Answer(requests.Response):
    def __init__(self, url, wanted):
        super().__init__()
        self.status_code, self.url, self.wanted = 200, url, wanted

    def json(self):
        return ANSWERS[self.url.removeprefix("https://api.foxglove.dev")]

    def iter_content(self, chunk_size):
        # The real API only sends the topics that were asked for.
        import io
        from mcap.reader import make_reader
        from mcap.writer import Writer

        buffer, channels = io.BytesIO(), {}
        writer = Writer(buffer)
        writer.start()
        with open("sample.mcap", "rb") as f:
            for schema, channel, message in make_reader(f).iter_messages(topics=self.wanted):
                if channel.topic not in channels:
                    schema_id = writer.register_schema(schema.name, schema.encoding, schema.data)
                    channels[channel.topic] = writer.register_channel(
                        channel.topic, channel.message_encoding, schema_id
                    )
                writer.add_message(channels[channel.topic], message.log_time, message.data, message.publish_time)
        writer.finish()
        yield buffer.getvalue()


topics = []


def post(url, json=None, **_):
    topics[:] = json["topics"]
    return Answer(url, None)


requests.post = post
requests.get = lambda url, **_: Answer(url, list(topics))
"""

path = example / "FoxgloveDataPlatform.ipynb"
notebook = nbformat.read(path, as_version=4)
install = next(i for i, c in enumerate(notebook.cells) if c.source.startswith("# install some dependencies"))
notebook.cells.insert(install + 1, nbformat.v4.new_code_cell(FAKE_API))
if args.image:
    del notebook.cells[install]
    nbformat.write(notebook, path)
    path.chmod(0o666)
    command = ["docker", "run", "--rm", "-v", f"{example}:/home/jupyter/sample", "-w", "/home/jupyter", args.image]
    command += (
        "pipenv run jupyter nbconvert --to notebook --execute --inplace sample/FoxgloveDataPlatform.ipynb".split()
    )
    subprocess.run(command, check=True)
    notebook = nbformat.read(path, as_version=4)
else:
    NotebookClient(notebook, timeout=600, resources={"metadata": {"path": str(example)}}).execute()


def output(source: str, kind: str) -> str:
    cell = next(c for c in notebook.cells if c.cell_type == "code" and source in c.source)
    return next((o["data"][kind] for o in cell.outputs if kind in o.get("data", {})), "")


table = [line.split(maxsplit=1)[1].split() for line in output("GROUP BY class_name", "text/plain").splitlines()[1:]]
expect(sorted(table), [["adult", "pedestrian", "1"], ["bus", "1"], ["car", "3"]], "objects per class")
expect("1.2992" in output('columns=["lat", "lon"]', "text/plain"), True, "table of GPS positions")
expect("leaflet" in output("import folium", "text/html"), True, "map of the route")
expect(bool(output("pd.DataFrame(imu_messages).plot", "image/png")), True, "plot of the acceleration")
expect(bool(output("res.plot.bar", "image/png")), True, "plot of the classes")
