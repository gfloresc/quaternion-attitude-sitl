# Video pipeline

Gazebo recordings → frames drawn with PIL (`overlays.py`) → narration with the Kokoro neural
voice → ffmpeg mux → SRT. Typography and layout of the lab's other supplementary videos (Carlito), all on
white: white cover, section cards and end card, white panels with dark ink over the footage.

```
shots.yaml        shot list (kind, scenario, controller(s), sim-time window, speed, captions)
meta.yaml         cover and end card text
make_narration.py narration.yaml templated from analysis/out/*_metrics.json (numbers = tables)
make_video.py     compositor: cover, cards, flight shots (name tag, plot panel with time cursor,
                  readout bar, caption band), comparison shots, LaTeX formula overlay, ffmpeg mux,
                  loudnorm -16 LUFS, SRT sidecar (no burned-in subtitles), contact sheet, chapters.txt
overlays.py       drawing primitives
pip_plots.py      plots of the panels (matplotlib, paper style)
tts_kokoro.py     narration (kokoro-onnx); run by make_video.py with $KOKORO_PYTHON
fonts/            Carlito (OFL)
assets/logos/     TAMIU, RAPTOR Lab, Cinvestav (institutional marks, not covered by the MIT license)
out/              paper_video.mp4, paper_video.srt, contact_sheet.png
```

Voice: Kokoro v1.0 (`af_heart`), offline. `make_video.py` calls `tts_kokoro.py` with the
interpreter in `$KOKORO_PYTHON` (a venv with `kokoro-onnx` and `soundfile`) and the model files
`kokoro-v1.0.onnx`, `voices-v1.0.bin` in `$KOKORO_DIR`; the defaults point to the copies on the
lab machine. Model files: https://github.com/thewh1teagle/kokoro-onnx/releases.

Recordings: every scenario run accepts `--record`, which loads the `quat_att_cam` world
(tripod camera at a fixed pose + follow-camera rig moved by the `FollowCamera` plugin,
both with `gz::sim::systems::CameraVideoRecorder`, 1920x1080, 60 fps, sim time) and stores
`logs/<scenario>/<run>_{tripod,follow}.mp4` plus the sim-time stamps in `<run>_run.json`.
HUD clocks and PiP plots are generated from the ULog, so they are consistent with the
recording by construction (same sim time base).

`make video` (from the repository root) or `make -C video draft` for a fast low-resolution check.
