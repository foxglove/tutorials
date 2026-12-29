"""Helpers shared by the checks that run the examples."""

import os
import runpy
import shutil
import signal
import sys
import tempfile
from collections import Counter
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]


def copy_example(folder: str) -> Path:
    """Copies an example to a temporary folder, so a check never changes the repository."""
    target = Path(tempfile.mkdtemp()) / Path(folder).name
    shutil.copytree(ROOT / folder, target)
    return target


def run_script(script: Path, stop_after: int = 0, replace: dict = {}) -> None:
    """Runs a script the way a reader does, from its own folder.

    stop_after: press Ctrl-C after this many seconds, for the examples that run until stopped.
    replace: settings a reader has to edit, as {old text: new text}.
    """
    source = script.read_text(encoding="utf-8")
    for old, new in replace.items():
        if old not in source:
            sys.exit(f"{script.name} no longer contains {old!r}. Update its check in .utils/checks.")
        source = source.replace(old, new)
    script.write_text(source, encoding="utf-8")

    os.chdir(script.parent)
    sys.path.insert(0, str(script.parent))
    sys.argv = [script.name]
    if stop_after:
        signal.signal(signal.SIGALRM, signal.default_int_handler)
        signal.alarm(stop_after)
    runpy.run_path(str(script), run_name="__main__")
    signal.alarm(0)


def count_messages(mcap_file: Path) -> Counter:
    """Counts the messages on each topic of an MCAP file."""
    from mcap.reader import make_reader

    counts = Counter()
    with open(mcap_file, "rb") as f:
        for _, channel, _ in make_reader(f).iter_messages():
            counts[channel.topic] += 1
    return counts


def expect(actual, expected, what: str) -> None:
    if actual != expected:
        sys.exit(f"{what}: expected {expected}, got {actual}")
    print(f"OK: {what}")
