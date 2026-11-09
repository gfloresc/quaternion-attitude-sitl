# Video pipeline (video/STYLE.md). Requires the recordings produced by the scenario runs with
# --record (logs/*/*_tripod.mp4, *_follow.mp4), the analysis outputs (analysis/out) and the
# Piper voice in video/voices (see voices/README.md).
PY ?= python3

.PHONY: video draft narration clean

video: narration
	$(PY) make_video.py

draft: narration
	$(PY) make_video.py --draft

narration:
	$(PY) make_narration.py

clean:
	rm -rf out/frames out/clips out/audio
