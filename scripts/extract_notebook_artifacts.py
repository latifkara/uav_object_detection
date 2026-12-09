"""Extract the training artifacts embedded in an executed notebook.

The training notebook prints its artifacts (weights + result images) as one
base64 line prefixed with ``ARTIFACT_ZIP_BASE64:``. This is a fallback for
remote kernels (e.g. the Colab extension for VS Code) where downloading files
is not possible. This script decodes that line into ``OUT_DIR`` and removes it
from the notebook so the payload never gets committed.

Usage: python scripts/extract_notebook_artifacts.py NOTEBOOK OUT_DIR
"""

from __future__ import annotations

import argparse
import base64
import io
import json
import zipfile
from pathlib import Path

PAYLOAD_MARKER = "ARTIFACT_ZIP_BASE64:"


def _output_text(output: dict) -> str:
    text = output.get("text", "")
    return "".join(text) if isinstance(text, list) else text


def extract(notebook_path: Path, out_dir: Path) -> list[Path]:
    """Decode the embedded artifact zip into ``out_dir`` and strip it from the notebook."""
    notebook_path = Path(notebook_path)
    out_dir = Path(out_dir)
    nb = json.loads(notebook_path.read_text(encoding="utf-8"))

    payload: str | None = None
    for cell in nb.get("cells", []):
        kept = []
        for output in cell.get("outputs", []):
            text = _output_text(output)
            if PAYLOAD_MARKER in text:
                payload = text.split(PAYLOAD_MARKER, 1)[1].strip().split()[0]
                continue
            kept.append(output)
        if "outputs" in cell:
            cell["outputs"] = kept

    if payload is None:
        raise ValueError(f"No {PAYLOAD_MARKER} line found in {notebook_path}")

    out_dir.mkdir(parents=True, exist_ok=True)
    with zipfile.ZipFile(io.BytesIO(base64.b64decode(payload))) as zf:
        zf.extractall(out_dir)
        written = [out_dir / name for name in zf.namelist() if not name.endswith("/")]

    notebook_path.write_text(json.dumps(nb, indent=1, ensure_ascii=False) + "\n", encoding="utf-8")
    return written


def main() -> None:
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("notebook", type=Path)
    parser.add_argument("out_dir", type=Path)
    args = parser.parse_args()
    for path in extract(args.notebook, args.out_dir):
        print(path)


if __name__ == "__main__":
    main()
