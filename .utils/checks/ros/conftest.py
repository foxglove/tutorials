"""Shared by the ROS checks: starts commands, watches their output, and names the example that failed."""

import os
import re
import signal
import subprocess
import sys
import threading
import time
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).parents[1]))


# Without these, output that goes to a program instead of a screen only shows when a node ends
UNBUFFERED = {"PYTHONUNBUFFERED": "1", "RCUTILS_LOGGING_BUFFERED_STREAM": "0", "ROSCONSOLE_STDOUT_LINE_BUFFERED": "1"}


class Command:
    """A command that runs in the background until the check ends."""

    def __init__(self, command, cwd=None, env=None):
        self.name = " ".join(str(part) for part in command).split('"$@" ')[-1]  # without sourcing the workspace
        self.output = ""
        self.process = subprocess.Popen(
            [str(part) for part in command],
            cwd=cwd,
            env={**os.environ, **UNBUFFERED, **(env or {})},
            stdout=subprocess.PIPE,
            stderr=subprocess.STDOUT,
            start_new_session=True,
            encoding="utf-8",
            errors="replace",
        )
        threading.Thread(target=self._read, daemon=True).start()

    def _read(self):
        for line in self.process.stdout:
            self.output += re.sub(r"\x1b\[[0-9;]*m", "", line)

    def wait_for(self, *patterns, timeout=60):
        """Waits until every pattern has shown up in the output."""
        end = time.monotonic() + timeout
        while missing := [p for p in patterns if not re.search(p, self.output)]:
            if time.monotonic() > end:
                pytest.fail(f"`{self.name}` never printed {missing}\n--- its output:\n{self.output[-6000:]}", False)
            time.sleep(0.2)

    def stop(self):
        for sig, seconds in ((signal.SIGINT, 10), (signal.SIGKILL, 10)):
            try:
                os.killpg(self.process.pid, sig)
                self.process.wait(seconds)
            except ProcessLookupError:
                return
            except subprocess.TimeoutExpired:
                continue


@pytest.fixture
def start():
    """Starts a command and stops it when the check ends."""
    running = []

    def start_command(*command, **options):
        running.append(Command(command, **options))
        return running[-1]

    yield start_command
    for command in reversed(running):
        command.stop()
        print(f"--- output of `{command.name}`:\n{command.output[-6000:]}")  # pytest only shows it after a failure


def wait_until(condition, what, timeout=60):
    """Waits until condition() returns something, and returns it."""
    end = time.monotonic() + timeout
    while not (result := condition()):
        if time.monotonic() > end:
            pytest.fail(f"Waited {timeout} s for {what}", False)
        time.sleep(0.1)
    return result


def run_until_it_works(*command, timeout=60):
    """Repeats a `ros2` command that needs a node which may not have been discovered yet."""
    arguments = [str(part) for part in command]
    options = {"stdout": subprocess.PIPE, "stderr": subprocess.STDOUT, "encoding": "utf-8"}
    results = []

    def works():
        results.append(subprocess.run(arguments, **options))
        return results[-1].returncode == 0

    wait_until(works, f"`{' '.join(arguments)}` to work", timeout)
    return results[-1].stdout


def run(*command, **options):
    """Runs a command to its end and returns its output. Fails when the command fails."""
    done = subprocess.run(
        [str(part) for part in command], stdout=subprocess.PIPE, stderr=subprocess.STDOUT, encoding="utf-8", **options
    )
    print(done.stdout)
    if done.returncode:
        pytest.fail(f"`{' '.join(str(part) for part in command)}` failed:\n{done.stdout[-6000:]}", False)
    return done.stdout


def example(folder):
    """Says which example a check runs, for the summary of a failed run."""
    return pytest.mark.example(folder)


def pytest_configure(config):
    config.addinivalue_line("markers", "example(folder): the example that the check runs")


@pytest.hookimpl(hookwrapper=True)
def pytest_runtest_makereport(item, call):
    report = (yield).get_result()
    marker = item.get_closest_marker("example")
    if report.failed and marker:
        # GitHub shows this line on the pull request, and the weekly issue lists it.
        reason = re.sub("^Failed: ", "", call.excinfo.exconly()).splitlines()[0][:300]
        name = f"{marker.args[0]} on ROS {os.environ['ROS_DISTRO'].capitalize()}"
        with open(os.environ.get("GITHUB_STEP_SUMMARY", os.devnull), "a", encoding="utf-8") as summary:
            summary.write(f"- `{name}`: {reason}\n")
        capture = item.config.pluginmanager.getplugin("capturemanager")
        with capture.global_and_fixture_disabled():
            print(f"\n::error title={name}::{reason}")
