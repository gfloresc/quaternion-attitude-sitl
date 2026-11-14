#!/usr/bin/env python3
"""Narration with the Kokoro neural voice (offline, kokoro-onnx).  Run with a Python that has
kokoro-onnx and soundfile (make_video.py uses $KOKORO_PYTHON) and the model files
kokoro-v1.0.onnx / voices-v1.0.bin in $KOKORO_DIR.

    python tts_kokoro.py job.json      job = {"voice": "af_heart", "out": dir, "lines": {id: text}}
"""
import json, os, sys
from pathlib import Path

import numpy as np


def main():
    from kokoro_onnx import Kokoro
    import soundfile as sf
    job = json.loads(Path(sys.argv[1]).read_text())
    model = Path(os.environ.get("KOKORO_DIR", "/home/gera/proyectos/go2-body-control/third_party/kokoro"))
    kokoro = Kokoro(str(model / "kokoro-v1.0.onnx"), str(model / "voices-v1.0.bin"))
    for sid, text in job["lines"].items():
        audio, rate = kokoro.create(text, voice=job["voice"], speed=float(job.get("speed", 1.0)), lang="en-us")
        sf.write(Path(job["out"]) / f"{sid}.wav", np.asarray(audio, np.float32), rate, subtype="PCM_16")
        print(f"{sid}: {len(audio) / rate:.1f} s")


if __name__ == "__main__":
    main()
