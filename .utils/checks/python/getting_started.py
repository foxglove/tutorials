"""Runs every cell of the Getting Started notebook, install cell included."""

import sys
from pathlib import Path

import nbformat
from nbclient import NotebookClient

sys.path.insert(0, str(Path(__file__).parents[1]))
from common import copy_example, expect

example = copy_example("jupyter_notebooks/getting_started")
notebook = nbformat.read(example / "GettingStarted.ipynb", as_version=4)
NotebookClient(notebook, timeout=600, resources={"metadata": {"path": str(example)}}).execute()

viewers = [c for c in notebook.cells if c.cell_type == "code" and ".show(" in c.source]
shown = [any("application/vnd.jupyter.widget-view+json" in o.get("data", {}) for o in c.outputs) for c in viewers]
expect(shown, [True] * 4, "cells that show the Foxglove viewer")
