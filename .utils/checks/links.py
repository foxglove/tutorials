"""Checks that the links in the READMEs, the other Markdown files and the notebooks still open.

A link is broken when the page is gone (404 or 410) or its site no longer exists. Some sites turn automated visitors
away or are down for a moment, so any other answer is only a warning.
"""

import json
import re
import socket
import subprocess
import sys
import time
import urllib.error
import urllib.parse
import urllib.request
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

ROOT = Path(__file__).resolve().parents[2]
SKIP = ("http://localhost", "http://127.0.0.1")

# Datasets that a script opens itself, without a link in the README
DATASETS = {
    "https://storage.googleapis.com/gresearch/robotics/berkeley_autolab_ur5/0.1.0/dataset_info.json": (
        "datasets/open_x_embodiment/visualize_berkeley_autolab_ur5.py"
    ),
}

# Links into this repository, which are checked against the files of the pull request
OWN_FILES = re.compile(
    r"https://(?:github\.com|colab\.research\.google\.com/github)/foxglove/tutorials/(?:tree|blob)/main/(.*)"
)


def read_text(path: Path) -> str:
    text = path.read_text(encoding="utf-8")
    if path.suffix == ".ipynb":
        text = "\n".join("".join(c["source"]) for c in json.loads(text)["cells"] if c["cell_type"] == "markdown")
    return text


def find_links() -> dict:
    """Returns every link with the files that have it."""
    links = {url: {file} for url, file in DATASETS.items()}
    listed = subprocess.run(
        ["git", "ls-files", "*.md", "*.ipynb"], cwd=ROOT, capture_output=True, text=True, check=True
    )
    for name in listed.stdout.splitlines():
        text = read_text(ROOT / name)
        for url in re.findall(r"https?://[^\s<>\"'`)\]]+", text):
            links.setdefault(url.rstrip(".,;:"), set()).add(name)
        for target in re.findall(r"\]\(\s*<?([^)\s>#]+)", text):
            if not re.match(r"[a-z]+:", target):
                links.setdefault(target, set()).add(name)
    return {link: files for link, files in links.items() if not link.startswith(SKIP)}


def check(link: str, files: set) -> tuple:
    """Returns "ok", "warning" or "broken", and the reason."""
    if not link.startswith("http") or OWN_FILES.match(link):
        own = OWN_FILES.match(link)
        path = urllib.parse.unquote(own.group(1) if own else link).split("#")[0].split("?")[0]
        missing = [
            f
            for f in files
            if not ((ROOT if own or path.startswith("/") else (ROOT / f).parent) / path.lstrip("/")).exists()
        ]
        return ("broken", "no such file in this repository") if missing else ("ok", "")

    url = link.split("#")[0]
    if re.match(r"https://(youtu\.be|www\.youtube\.com)/", url):
        # A removed video still has a page, but no preview
        url = f"https://www.youtube.com/oembed?format=json&url={urllib.parse.quote(url, safe='')}"
    headers = {
        "User-Agent": "Mozilla/5.0 (X11; Linux x86_64) AppleWebKit/537.36 (KHTML, like Gecko) Chrome/140.0 Safari/537.36"
    }
    for attempt in range(3):
        try:
            with urllib.request.urlopen(urllib.request.Request(url, headers=headers), timeout=30):
                return "ok", ""
        except urllib.error.HTTPError as error:
            answer = f"answered {error.code}"
            if error.code in (404, 410) or ("oembed" in url and error.code == 400):
                return "broken", answer
        except (OSError, ValueError) as error:
            answer = str(error)
            if getattr(getattr(error, "reason", None), "errno", None) == socket.EAI_NONAME:
                return "broken", "the site doesn't exist"
        time.sleep(2 * attempt + 1)
    return "warning", answer


def main() -> None:
    links = find_links()
    with ThreadPoolExecutor(16) as pool:
        results = list(pool.map(lambda item: check(*item), links.items()))
    broken = 0
    for (link, files), (state, reason) in sorted(zip(links.items(), results), key=lambda r: r[1][0]):
        where = ", ".join(sorted(files))
        if state == "broken":
            broken += 1
            print(f"::error title=Broken link in {where}::{link} ({reason})")
        elif state == "warning":
            print(f"::warning title=Link that couldn't be checked in {where}::{link} ({reason})")
        else:
            print(f"OK: {link}")
    print(f"{len(links)} links, {broken} broken")
    sys.exit(1 if broken else 0)


if __name__ == "__main__":
    main()
