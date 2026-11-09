# Video pipeline

Follows `../pack/video/STYLE.md` (not in the repo): Gazebo recordings → Python/ffmpeg
compositing → Piper TTS → mux → SRT.

```
shots.yaml        shot list (scenario, controller, sim-time window, speed, overlays)
meta.yaml         title / end card text
make_narration.py narration.yaml templated from analysis/out/*_metrics.json (numbers = tables)
make_video.py     compositor: frames (PIL + Inter), PiP plots (matplotlib, paper style), HUD,
                  2x2 grids, LaTeX formula overlay, Piper TTS, ffmpeg mux, loudnorm -16 LUFS,
                  SRT + burned-in captions, contact sheet
overlays.py       cards, lower third, HUD, captions, PiP card
pip_plots.py      PiP plot rendering
fonts/            Inter Regular / SemiBold (OFL)
voices/           Piper voice (download instructions inside)
out/              paper_video.mp4, paper_video_subtitled.mp4, paper_video.srt, contact_sheet.png
```

Recordings: every scenario run accepts `--record`, which loads the `quat_att_cam` world
(tripod camera at a fixed pose + follow-camera rig moved by the `FollowCamera` plugin,
both with `gz::sim::systems::CameraVideoRecorder`, 1920x1080, 60 fps, sim time) and stores
`logs/<scenario>/<run>_{tripod,follow}.mp4` plus the sim-time stamps in `<run>_run.json`.
HUD clocks and PiP plots are generated from the ULog, so they are consistent with the
recording by construction (same sim time base).

Logos: the RAPTOR Lab and TAMIU logos are not in the pack; `overlays.py` draws flagged
placeholder boxes (see `report.md`).

`make video` (from the repository root) or `make -C video draft` for a fast low-resolution check.
