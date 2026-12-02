"""
CADPrompt dataset access (Alrashedy et al., ICLR 2025 — "Generating CAD Code
with Vision-Language Models for 3D Designs").

200 DeepCAD objects, each with a plain-language prompt, a prompt with specific
measurements, expert CadQuery code and a ground-truth STL. The dataset is not
vendored; fetch it once with:

    python -m cad_bench.cadprompt fetch

which clones https://github.com/Kamel773/CAD_Code_Generation into
``cad_bench/data/`` (git-ignored). Override the location with CADPROMPT_DIR.
"""

from __future__ import annotations

import json
import os
import re
import subprocess
import sys
from dataclasses import dataclass
from pathlib import Path
from typing import List, Optional

BENCH_DIR = Path(__file__).resolve().parent
DEFAULT_ROOT = BENCH_DIR / "data" / "CAD_Code_Generation"
REPO_URL = "https://github.com/Kamel773/CAD_Code_Generation"


def dataset_root() -> Path:
    return Path(os.getenv("CADPROMPT_DIR", str(DEFAULT_ROOT))) / "CADPrompt"


@dataclass
class Task:
    id: str
    prompt: str               # plain description
    prompt_dims: str          # description with specific measurements
    gt_stl: Path
    gt_faces: int

    @property
    def complexity(self) -> str:
        # CADPrompt splits by mesh complexity; we split at the GT face-count median (88).
        return "complex" if self.gt_faces > 88 else "simple"


_CQ = re.compile(r"\b(using|with|in)\s+(CAD\s?Query|CADQuery|cadquery)\b", re.I)


def _clean(text: str) -> str:
    """Make the prompt library-neutral (the originals say 'using CADQuery')."""
    text = _CQ.sub("", text)
    text = re.sub(r"\bCAD\s?Query\b", "CAD", text, flags=re.I)
    return re.sub(r"\s{2,}", " ", text).strip()


def load_tasks(ids: Optional[List[str]] = None) -> List[Task]:
    root = dataset_root()
    if not root.exists():
        raise SystemExit(f"CADPrompt not found at {root}. Run: python -m cad_bench.cadprompt fetch")
    tasks = []
    for d in sorted(root.iterdir()):
        if not d.is_dir() or (ids and d.name not in ids):
            continue
        try:
            p = (d / "Natural_Language_Descriptions_Prompt.txt").read_text().strip()
            pd = (d / "Natural_Language_Descriptions_Prompt_with_specific_measurements.txt").read_text().strip()
            gt = json.loads((d / "Ground_Truth.json").read_text())["Ground_Truth"]
        except Exception:
            continue
        tasks.append(Task(d.name, _clean(p), _clean(pd), d / "Ground_Truth.stl", int(gt.get("Number_of_Faces", 0))))
    return tasks


def fetch() -> None:
    target = Path(os.getenv("CADPROMPT_DIR", str(DEFAULT_ROOT)))
    if target.exists():
        print(f"already present: {target}")
        return
    target.parent.mkdir(parents=True, exist_ok=True)
    subprocess.check_call(["git", "clone", "--depth", "1", REPO_URL, str(target)])


if __name__ == "__main__":
    if len(sys.argv) > 1 and sys.argv[1] == "fetch":
        fetch()
    elif len(sys.argv) > 1 and sys.argv[1] == "prompts":
        # Dump prompts (never ground truth) for a generator to consume.
        variant = sys.argv[2] if len(sys.argv) > 2 else "dims"
        for t in load_tasks(sys.argv[3:] or None):
            print(json.dumps({"id": t.id, "complexity": t.complexity,
                              "prompt": t.prompt_dims if variant == "dims" else t.prompt}))
    else:
        ts = load_tasks()
        print(f"{len(ts)} tasks; simple={sum(t.complexity == 'simple' for t in ts)}")
