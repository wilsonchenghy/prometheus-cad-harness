"""Split a multi-program batch file ('### <task_id>' headers) into generations/<run>/<id>.py.

    python -m cad_bench.split_batch <batch.txt> <run_name>
"""
import re
import sys
from pathlib import Path

GEN = Path(__file__).resolve().parent / "generations"


def split(batch: str, run: str) -> int:
    text = Path(batch).read_text()
    parts = re.split(r"^### +(\S+)\s*$", text, flags=re.M)
    out = GEN / run
    out.mkdir(parents=True, exist_ok=True)
    n = 0
    for i in range(1, len(parts), 2):
        (out / f"{parts[i]}.py").write_text(parts[i + 1].strip() + "\n")
        n += 1
    return n


if __name__ == "__main__":
    print(split(sys.argv[1], sys.argv[2]), "programs written")
