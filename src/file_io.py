"""Shared JSON encoding and all-or-nothing publication of new result directories."""

import json
import tempfile
from contextlib import contextmanager
from pathlib import Path


def read_json(path):
    return json.loads(Path(path).read_text(encoding="utf-8-sig"))


def write_json(path, data, *, indent=2, compact=False):
    separators = (",", ":") if compact else None
    text = json.dumps(data, ensure_ascii=False, allow_nan=False, indent=indent, separators=separators)
    Path(path).write_text(text + "\n", encoding="utf-8")


@contextmanager
def result_directory(output):
    """Stage on the destination filesystem and publish only on success."""
    output = Path(output)
    if output.exists():
        raise FileExistsError(f"输出目录已存在，请用 --output 指定新目录：{output}")
    output.parent.mkdir(parents=True, exist_ok=True)
    with tempfile.TemporaryDirectory(dir=output.parent) as temporary:
        staged = Path(temporary) / "result"
        staged.mkdir()
        yield staged
        if output.exists():
            raise FileExistsError(output)
        staged.rename(output)
