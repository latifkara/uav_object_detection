import base64
import io
import json
import zipfile

from extract_notebook_artifacts import PAYLOAD_MARKER, extract


def _zip_bytes(files: dict[str, bytes]) -> bytes:
    buf = io.BytesIO()
    with zipfile.ZipFile(buf, "w") as zf:
        for name, data in files.items():
            zf.writestr(name, data)
    return buf.getvalue()


def _write_notebook(path, outputs):
    nb = {
        "cells": [
            {
                "cell_type": "code",
                "execution_count": 1,
                "metadata": {},
                "source": ["print('x')"],
                "outputs": outputs,
            }
        ],
        "metadata": {},
        "nbformat": 4,
        "nbformat_minor": 5,
    }
    path.write_text(json.dumps(nb), encoding="utf-8")


def test_extract_decodes_and_strips(tmp_path):
    payload = base64.b64encode(_zip_bytes({"a.txt": b"hi"})).decode()
    nb_path = tmp_path / "nb.ipynb"
    _write_notebook(
        nb_path,
        [
            {"output_type": "stream", "name": "stdout", "text": ["mAP50: 0.9\n"]},
            {
                "output_type": "stream",
                "name": "stdout",
                "text": [PAYLOAD_MARKER + payload + "\n"],
            },
        ],
    )
    out = tmp_path / "out"

    written = extract(nb_path, out)

    assert (out / "a.txt").read_bytes() == b"hi"
    assert out / "a.txt" in written
    text = nb_path.read_text(encoding="utf-8")
    assert "ARTIFACT_ZIP_BASE64" not in text
    assert "mAP50: 0.9" in text


def test_extract_without_payload_raises(tmp_path):
    nb_path = tmp_path / "nb.ipynb"
    _write_notebook(nb_path, [{"output_type": "stream", "name": "stdout", "text": "nothing\n"}])
    try:
        extract(nb_path, tmp_path / "out")
    except ValueError as exc:
        assert "ARTIFACT_ZIP_BASE64" in str(exc)
    else:
        raise AssertionError("expected ValueError")
