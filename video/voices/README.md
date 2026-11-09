Piper voice used for the narration (not versioned, ~120 MB):

    cd video/voices
    for f in en_US-ryan-high.onnx en_US-ryan-high.onnx.json; do
      curl -L -o $f "https://huggingface.co/rhasspy/piper-voices/resolve/main/en/en_US/ryan/high/$f"
    done

Fallback: en_US-lessac-high (same path pattern, `lessac`).
