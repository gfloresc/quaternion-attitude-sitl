#!/usr/bin/env python3
"""Composite the paper video from the recordings, ULogs, metrics and narration.
Deterministic: every frame is drawn with PIL (video/overlays.py) and muxed with ffmpeg;
narration with a neural voice (Kokoro, offline; video/tts_kokoro.py); captions as SRT.

Shot kinds (video/shots.yaml):
  cover    title card: vehicle frame under a white gradient, title, authors, institutions, logos
  card     dark section card (kicker, title, body)
  formula  Eq. (43) with term highlights over a static x500 frame
  clip     plain recording with an optional caption band
  flight   one recording retimed to a sim-time window + name tag, plot panel with time cursor,
           readout bar, caption band
  compare  2 or 4 synchronised recordings (same window) + name tags, per-controller readouts
           from the metrics JSON, comparison plots
  end      white end card: repository, paper, logos
Audio: one narration wav per shot, loudness-normalised to -16 LUFS; a shot is extended to the
length of its narration.

Outputs: video/out/paper_video.mp4, paper_video_subtitled.mp4, paper_video.srt, contact_sheet.png

Usage: python3 video/make_video.py [--shots title s1_proposed ...] [--draft]   (draft: 960x540, crf 28)
"""
from __future__ import annotations

import argparse, json, os, shutil, subprocess, sys, tempfile
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "analysis"))
import overlays as ov  # noqa: E402
from pip_plots import render_plot  # noqa: E402

OUT = HERE / "out"
FRAMES = OUT / "frames"
FPS = 30
W, H = ov.W, ov.H
CTRL_NAME = {"lipschitz": "Proposed", "lipschitz_ff1": "Proposed", "lipschitz_ff0": "Proposed, no feedforward",
             "native": "PX4 native cascade", "pd": "Quaternion PD", "ftsmc": "Sliding mode (QFTSMC)"}
# the narration is written as read; these are only spelled out for the voice
SAY = {"PX4": "P X four", "x500": "X five hundred", "Eq.": "equation", "N m": "newton metres"}


def ffmpeg():
    exe = shutil.which("ffmpeg")
    if exe:
        return exe
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def run(cmd, quiet=True):
    r = subprocess.run(cmd, stdout=subprocess.DEVNULL if quiet else None, stderr=subprocess.PIPE, text=True)
    if r.returncode != 0:
        raise RuntimeError(f"command failed: {' '.join(map(str, cmd))}\n{r.stderr[-2000:]}")


# ───────────────────────────── data access ─────────────────────────────
def run_json(scenario, name):
    return json.load(open(ROOT / "logs" / scenario / f"{name}_run.json"))


def npz(scenario, name):
    return np.load(ROOT / "analysis" / "out" / f"{scenario}_{name}.npz")


def metrics(scenario):
    return json.load(open(ROOT / "analysis" / "out" / f"{scenario}_metrics.json"))


def ref_time(scenario, name):
    """sim time of the shot's reference instant (S1/S4: activation; S2: step; S3: start of laps; S5: reference start)."""
    if scenario in ("s1", "s4"):
        w = np.loadtxt(ROOT / "logs" / scenario / f"{name}_wrench.csv", delimiter=",", skiprows=1)
        return float(w[0, 0])
    if scenario == "s2":
        ctrl, ang = name.rsplit("_", 1)
        return float(metrics("s2")[ang][ctrl]["t_step"])
    if scenario == "s3":
        ctrl, per = name.rsplit("_T", 1)
        return float(metrics("s3")[per][ctrl]["window"][0])
    if scenario == "s5":
        return float(metrics("s5")[name]["t0"])
    raise KeyError(scenario)


def recording(scenario, name, camera):
    for r in run_json(scenario, name).get("recordings", []):
        if r["camera"] == camera:
            return r
    return None


def camera_of(scenario):
    return "follow" if scenario in ("s2", "s3", "s5") else "tripod"


# ───────────────────────────── narration ─────────────────────────────
def synthesize(narration: dict, voice: str):
    """One wav per narrated shot in out/audio (re-made when narration.yaml is newer)."""
    audio = OUT / "audio"; audio.mkdir(parents=True, exist_ok=True)
    stamp = (HERE / "narration.yaml").stat().st_mtime
    todo = {}
    for sid, n in narration.items():
        wav = audio / f"{sid}.wav"
        if not wav.exists() or wav.stat().st_mtime < stamp:
            text = n["text"]
            for k, v in SAY.items():
                text = text.replace(k, v)
            todo[sid] = text
    if not todo:
        return
    py = os.environ.get("KOKORO_PYTHON", "/home/gera/proyectos/go2-body-control/.venv-media/bin/python")
    job = audio / "job.json"; job.write_text(json.dumps(dict(voice=voice, out=str(audio), lines=todo)))
    run([py, str(HERE / "tts_kokoro.py"), str(job)], quiet=False)
    job.unlink()


def wav_duration(path: Path) -> float:
    import wave
    with wave.open(str(path)) as w:
        return w.getnframes() / w.getframerate()


# ───────────────────────────── frame generation ─────────────────────────────
class Shot:
    def __init__(self, spec, narration, draft=False):
        self.spec = spec; self.id = spec["id"]; self.draft = draft
        self.narr = narration.get(self.id)
        self.dir = FRAMES / self.id
        self.frames = 0
        wav = OUT / "audio" / f"{self.id}.wav"
        self.audio = wav if self.narr and wav.exists() else None
        self.audio_dur = wav_duration(wav) if self.audio else 0.0

    def path(self, i):
        return self.dir / f"{i:05d}.png"

    def duration(self):
        d = float(self.spec.get("duration", 0.0))
        if self.spec["kind"] in ("flight", "compare") and "window" in self.spec:
            d = sum((tb - ta) / sp for ta, tb, sp in segments(self.spec)) * len(self.spec.get("angles", [0]))
        return max(d, self.audio_dur + 0.8)


def segments(s):
    """[(t_from, t_to, playback speed)] of a shot window with an optional slow-motion part."""
    a, b = s["window"]; speed = float(s.get("speed", 1.0))
    if "slowmo" not in s:
        return [(a, b, speed)]
    sa, sb = s["slowmo"]["window"]; sp = float(s["slowmo"]["speed"])
    return [x for x in [(a, sa, speed), (sa, sb, sp), (sb, b, speed)] if x[1] > x[0]]


def write_frames(shot: Shot, images):
    shot.dir.mkdir(parents=True, exist_ok=True)
    for f in shot.dir.glob("*.png"):
        f.unlink()
    n = 0
    for img in images:
        if shot.draft:
            img = img.resize((W // 2, H // 2))
        img.convert("RGB").save(shot.path(n)); n += 1
    shot.frames = n


def still(shot: Shot, img):
    write_frames(shot, (img for _ in range(int(round(shot.duration() * FPS)))))


def formula_png(highlight: int | None, out: Path):
    """Eq. (43) in light ink with one term in the accent colour.  matplotlib draws TeX in a single
    colour, so the highlighted term and the rest are rendered separately with \\phantom keeping
    the layout, and composited."""
    import figstyle  # noqa: F401
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    terms = [r"\tau =", r"\Omega\times J\Omega - J\hat{\Omega}R_e^{\!\top}\Omega_d + J R_e^{\!\top}\dot\Omega_d",
             r"- k_1\,\mathrm{diag}(|\tilde\Omega|)\,q_e", r"- \kappa\,\tilde\Omega\sqrt{1-q_{0e}}", r"- k_3\,q_e", r"- k_4\,\tilde\Omega"]

    def layer(show, rgb, path):
        # the hairline rules pin both ends: matplotlib aligns TeX by its ink, and a phantom has none
        tex = r"$\rule{0.2pt}{0.2pt}" + " ".join(t if show(i) else rf"\phantom{{{t}}}" for i, t in enumerate(terms)) + r"\rule{0.2pt}{0.2pt}$"
        with mpl.rc_context({"savefig.bbox": "standard"}):
            fig = plt.figure(figsize=(14, 1.6), dpi=300)
            fig.text(0.5, 0.5, tex, ha="center", va="center", fontsize=26, color=tuple(c / 255 for c in rgb))
            fig.savefig(path, transparent=True, dpi=300); plt.close(fig)
        return Image.open(path).convert("RGBA")

    hl = None if highlight is None else highlight + 1
    img = layer(lambda i: i != hl, ov.LIGHT, out)
    if hl is not None:
        img.alpha_composite(layer(lambda i: i == hl, ov.ACCENT, out))
    img.save(out)
    return out


def formula_shot(shot: Shot):
    s = shot.spec
    bgp = HERE / s.get("background", "shots/static_x500.png")
    base = Image.open(bgp).convert("RGBA").resize((W, H)) if bgp.exists() else Image.new("RGBA", (W, H), (*ov.DARK, 255))
    labels = ["feedforward", "nonlinear coupling", "vanishing damping", "restoring term", "linear damping"]
    pngs = [Image.open(formula_png(i, OUT / f"formula_{i}.png")).convert("RGBA") for i in [None, 0, 1, 2, 3, 4]]
    for f in pngs:
        f.thumbnail((1700, 300))
    n = int(round(shot.duration() * FPS)); t_hl0, per = 4.0, 1.6

    def frames():
        for k in range(n):
            t = k / FPS
            idx = 0 if t < t_hl0 else min(5, 1 + int((t - t_hl0) // per))
            img = base.copy()
            ov.panel(img, (0, 650, W, 920), (*ov.DARK, 225))
            d = ImageDraw.Draw(img)
            d.text((110, 670), "Control law, Eq. (43)" if idx == 0 else labels[idx - 1], font=ov.font("sans", 30), fill=ov.ACCENT)
            f = pngs[idx]; img.alpha_composite(f, ((W - f.width) // 2, 720))
            yield img
    write_frames(shot, frames())


def clip_frames(mp4: Path, t_sim_rec_start: float, t_from: float, t_to: float, speed: float, n_out: int):
    """Frames of a recording for the sim-time window [t_from, t_to] at playback `speed` (list of PNG paths)."""
    tmp = Path(tempfile.mkdtemp(dir=OUT))
    ss = max(0.0, t_from - t_sim_rec_start)
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-ss", f"{ss:.3f}", "-t", f"{t_to - t_from:.3f}", "-i", str(mp4),
         "-vf", f"fps={FPS / speed:.4f}", "-vsync", "cfr", str(tmp / "%05d.png")])
    files = sorted(tmp.glob("*.png"))
    if files and len(files) < n_out:
        files += [files[-1]] * (n_out - len(files))
    return files[:n_out]


def clip_shot(shot: Shot):
    s = shot.spec; src = ROOT / s["source"]
    dur = shot.duration(); n = int(round(dur * FPS))
    files = clip_frames(src, 0.0, float(s.get("start", 0.0)), float(s.get("start", 0.0)) + dur, 1.0, n)
    cap = s.get("caption")

    def frames():
        for k, f in enumerate(files):
            img = Image.open(f).convert("RGBA").resize((W, H))
            if cap:
                ov.lower_third(img, cap[0], cap[1], alpha=ov.window_alpha(k / FPS, 0.5, dur - 0.5))
            yield img
    write_frames(shot, frames())


def interp(d, key_t, key_y, t, norm=False):
    y = d[key_y]
    if norm:
        y = np.linalg.norm(y, axis=1)
    return float(np.interp(t, d[key_t], y))


def speed_parts(sp):
    return [] if sp == 1 else [(f"      playback {sp:g}×", "sans")]


def flight_shot(shot: Shot):
    s = shot.spec; scenario = s["scenario"]; ctrl = s["controller"]
    suffix = (f"_T{s['period']}" if "period" in s else "") + ("_yawhold" if s.get("yawhold") else "")
    names = [f"{ctrl}_{a}" for a in s["angles"]] if "angles" in s else [ctrl + suffix]
    a, b = s["window"]
    cap = s.get("caption"); cap_s = float(s.get("caption_seconds", 4.0))
    images = []
    for ni, name in enumerate(names):
        rec = recording(scenario, name, camera_of(scenario)); t0 = ref_time(scenario, name); d = npz(scenario, name)
        plots = []
        for kind in s.get("plots", []):
            sig = (d["t"], d["qv"]) if kind == "qe" else (d["t_tau"], np.linalg.norm(d["tau"], axis=1))
            plots.append(render_plot({ctrl: sig}, kind, a, b, OUT / f"plot_{shot.id}_{name}_{kind}.png", size=(640, 300)))
        k_shot = 0
        for (ta, tb, sp) in segments(s):
            n = int(round((tb - ta) / sp * FPS))
            src = clip_frames(Path(rec["file"]), rec["t_sim_start"], t0 + ta, t0 + tb, sp, n) if rec else [None] * n
            for k in range(n):
                t_rel = ta + (tb - ta) * k / max(1, n)
                img = Image.open(src[k]).convert("RGBA").resize((W, H)) if src[k] is not None else Image.new("RGBA", (W, H), (*ov.DARK, 255))
                ov.name_tag(img, CTRL_NAME[ctrl], ov.CTRL_RGB[ctrl], 40, 40)
                y = ov.plot_panel(img, plots, W - 40 - 660, 40, (t_rel - a) / (b - a))
                parts = [(f"t = {t_rel:.2f} s      ", "sans")] + ov.QE + [(f" = {interp(d, 't', 'qv', t_rel):.3f}", "sans")]
                if s.get("hud_altitude") and "alt" in d.files:
                    parts.append((f"      h = {interp(d, 't', 'alt', t_rel):.1f} m", "sans"))
                ov.readout(img, parts + speed_parts(sp), 0, y + 12, right=W - 40)
                tsec = k_shot / FPS
                if scenario in ("s1", "s4") and bool(np.abs(d["W"][min(np.searchsorted(d["t_w"], t_rel), len(d["W"]) - 1)]).max() > 0.05):
                    ov.lower_third(img, "Disturbance", s.get("disturbance_label", "External torque"), accent=ov.ALERT)
                elif cap:
                    title = cap[1].format(angle=s["angles"][ni]) if "angles" in s else cap[1]
                    ov.lower_third(img, cap[0], title, alpha=ov.window_alpha(tsec, 0.2, cap_s))
                images.append(img); k_shot += 1
    need = int(round(shot.duration() * FPS))
    while images and len(images) < need:
        images.append(images[-1])
    write_frames(shot, iter(images))


def compare_shot(shot: Shot):
    """2 or 4 synchronised recordings with name tags, readouts from the metrics and comparison plots."""
    s = shot.spec; scenario = s["scenario"]; ctrls = s["controllers"]
    a, b = s["window"]; m = metrics(scenario)
    data = {c: (recording(scenario, c, camera_of(scenario)), ref_time(scenario, c), npz(scenario, c)) for c in ctrls}
    if len(ctrls) == 2:
        tw, th = 836, 470; pos = [(104, 110), (980, 110)]; px, py, psize = 104, 600, (1692, 330 if len(s["plots"]) == 1 else 160)
    else:
        tw, th = 656, 369; pos = [(60, 110), (736, 110), (60, 499), (736, 499)]; px, py, psize = 1412, 110, (448, 359)
    plots = []
    for kind in s["plots"]:
        sig = {c: ((data[c][2]["t"], data[c][2]["qv"]) if kind == "qe" else (data[c][2]["t_tau"], np.linalg.norm(data[c][2]["tau"], axis=1)))
               for c in reversed(ctrls)}
        plots.append(render_plot(sig, kind, a, b, OUT / f"plot_{shot.id}_{kind}.png", size=psize, labels=CTRL_NAME, legend=len(ctrls) == 2))
    fmt = s.get("readout")
    images = []
    for (ta, tb, sp) in segments(s):
        n = int(round((tb - ta) / sp * FPS))
        srcs = {c: (clip_frames(Path(r["file"]), r["t_sim_start"], t0 + ta, t0 + tb, sp, n) if r else [None] * n) for c, (r, t0, _) in data.items()}
        for k in range(n):
            t_rel = ta + (tb - ta) * k / max(1, n)
            img = Image.new("RGBA", (W, H), (*ov.DARK, 255))
            ov.header(img, s.get("kicker", "Comparison"), s["headline"], x=pos[0][0])
            for c, (x, y) in zip(ctrls, pos):
                tile = Image.open(srcs[c][k]).convert("RGBA").resize((tw, th)) if srcs[c][k] else Image.new("RGBA", (tw, th), (60, 60, 60, 255))
                img.alpha_composite(tile, (x, y))
                ov.name_tag(img, CTRL_NAME[c], ov.CTRL_RGB[c], x, y, size=28 if len(ctrls) == 2 else 24, h=50 if len(ctrls) == 2 else 44)
                if fmt:
                    ov.readout(img, [(fmt.format(**m[c]), "sans")], x, y + th - (56 if len(ctrls) == 2 else 48), size=26 if len(ctrls) == 2 else 22)
            yb = ov.plot_panel(img, plots, px, py, (t_rel - a) / (b - a))
            ov.readout(img, [(f"t = {t_rel:.2f} s", "sans")] + speed_parts(sp), px, yb + 10, size=24)
            images.append(img)
    need = int(round(shot.duration() * FPS))
    while len(images) < need:
        images.append(images[-1])
    write_frames(shot, iter(images))


# ───────────────────────────── assembly ─────────────────────────────
def encode_shot(shot: Shot, draft: bool):
    out = OUT / "clips" / f"{shot.id}.mp4"; out.parent.mkdir(exist_ok=True)
    dur = shot.frames / FPS
    cmd = [ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-framerate", str(FPS), "-i", str(shot.dir / "%05d.png")]
    if shot.audio:
        cmd += ["-i", str(shot.audio)]
        af = f"adelay={int(1000 * float(shot.spec.get('narration_delay', 0.4)))}:all=1,apad,aresample=48000"
    else:
        cmd += ["-f", "lavfi", "-i", "anullsrc=r=48000:cl=stereo"]
        af = "apad,aresample=48000"
    cmd += ["-t", f"{dur:.3f}", "-c:v", "libx264", "-crf", "28" if draft else "18", "-preset", "veryfast" if draft else "slow",
            "-pix_fmt", "yuv420p", "-af", af, "-ac", "2", "-c:a", "aac", "-b:a", "192k", "-shortest", str(out)]
    run(cmd)
    return out, dur


def concat_with_dissolves(clips, durations, out: Path, fade=0.4):
    """xfade chain between consecutive clips (400 ms cross-dissolve) + acrossfade."""
    if len(clips) == 1:
        shutil.copy(clips[0], out); return
    inputs = []
    for c in clips:
        inputs += ["-i", str(c)]
    vf = []; af = []; off = 0.0
    prev_v, prev_a = "[0:v]", "[0:a]"
    for i in range(1, len(clips)):
        off += durations[i - 1] - fade
        vo = f"[v{i}]"; ao = f"[a{i}]"
        vf.append(f"{prev_v}[{i}:v]xfade=transition=fade:duration={fade}:offset={off:.3f}{vo}")
        af.append(f"{prev_a}[{i}:a]acrossfade=d={fade}{ao}")
        prev_v, prev_a = vo, ao
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error"] + inputs + ["-filter_complex", ";".join(vf + af), "-map", prev_v, "-map", prev_a,
         "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "192k", str(out)])


def srt_time(t):
    h = int(t // 3600); m = int(t % 3600 // 60); s = t % 60
    return f"{h:02d}:{m:02d}:{s:06.3f}".replace(".", ",")


def write_srt(shots, starts, path: Path):
    k = 1; lines = []
    for sh, t0 in zip(shots, starts):
        if not sh.audio:
            continue
        chunks = ov.wrap_caption(sh.narr["text"])
        t0 += float(sh.spec.get("narration_delay", 0.4)); per = sh.audio_dur / len(chunks)
        for i, c in enumerate(chunks):
            lines += [str(k), f"{srt_time(t0 + i * per)} --> {srt_time(t0 + (i + 1) * per)}", c, ""]; k += 1
    path.write_text("\n".join(lines))


def contact_sheet(shots, path: Path):
    thumbs = []
    for sh in shots:
        f = sh.path(sh.frames // 2)
        if f.exists():
            im = Image.open(f).convert("RGB"); im.thumbnail((480, 270)); thumbs.append((sh.id, im))
    cols = 4; rows = -(-len(thumbs) // cols)
    sheet = Image.new("RGB", (cols * 490 + 10, rows * 305 + 10), (255, 255, 255)); d = ImageDraw.Draw(sheet)
    for i, (name, im) in enumerate(thumbs):
        x = 10 + (i % cols) * 490; y = 10 + (i // cols) * 305
        sheet.paste(im, (x, y)); d.text((x, y + 274), name, font=ov.font("sans", 20), fill=ov.INK)
    sheet.save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shots", nargs="*", default=None)
    ap.add_argument("--draft", action="store_true")
    ap.add_argument("--redo", nargs="*", default=None, help="redraw only these shots and reuse the frames of the others")
    a = ap.parse_args()
    spec = yaml.safe_load(open(HERE / "shots.yaml"))
    meta = yaml.safe_load(open(HERE / "meta.yaml"))
    narr_doc = yaml.safe_load(open(HERE / "narration.yaml"))
    narration = {n["id"]: n for n in narr_doc["shots"]}
    OUT.mkdir(parents=True, exist_ok=True); FRAMES.mkdir(exist_ok=True)
    ids = [s["id"] for s in spec["shots"]]
    synthesize({k: v for k, v in narration.items() if k in ids}, narr_doc.get("voice", "af_heart"))
    shots = [Shot(s, narration, a.draft) for s in spec["shots"] if (a.shots is None or s["id"] in a.shots)]
    for sh in shots:
        s = sh.spec; k = s["kind"]
        if a.redo is not None and sh.id not in a.redo and sh.dir.exists():
            sh.frames = len(list(sh.dir.glob("*.png")))
            continue
        print(f"[{sh.id}] {k} ({sh.duration():.1f} s)", flush=True)
        if k == "cover":
            still(sh, ov.cover(meta, HERE / s.get("background", "shots/static_x500.png")))
        elif k == "card":
            still(sh, ov.card(s["kicker"], s["title"], s.get("body", "")))
        elif k == "end":
            still(sh, ov.card(meta["end_kicker"], meta["end_title"], meta["end_body"], extra=meta["repo"], light=True, logos=True))
        elif k == "formula":
            formula_shot(sh)
        elif k == "flight":
            flight_shot(sh)
        elif k == "clip":
            clip_shot(sh)
        elif k == "compare":
            compare_shot(sh)
        for d in OUT.glob("tmp*"):   # extracted source frames (clip_frames)
            shutil.rmtree(d, ignore_errors=True)
    contact_sheet(shots, OUT / "contact_sheet.png")
    clips, durs = [], []
    for sh in shots:
        c, d = encode_shot(sh, a.draft); clips.append(c); durs.append(d)
    concat_with_dissolves(clips, durs, OUT / "paper_video_raw.mp4")
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-i", str(OUT / "paper_video_raw.mp4"), "-c:v", "copy",
         "-af", "loudnorm=I=-16:TP=-1.5:LRA=11", "-ar", "48000", "-c:a", "aac", "-b:a", "192k", str(OUT / "paper_video.mp4")])
    starts = [0.0]
    for d in durs[:-1]:
        starts.append(starts[-1] + d - 0.4)
    write_srt(shots, starts, OUT / "paper_video.srt")
    style = ("FontName=Carlito,FontSize=11,PrimaryColour=&H00F5F5F5,BackColour=&H281A1614,OutlineColour=&H281A1614,"
             "BorderStyle=4,Outline=0,Shadow=4,Alignment=2,MarginV=10")
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-i", str(OUT / "paper_video.mp4"),
         "-vf", f"subtitles={OUT / 'paper_video.srt'}:fontsdir={HERE / 'fonts'}:force_style='{style}'",
         "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-c:a", "copy", str(OUT / "paper_video_subtitled.mp4")])
    (OUT / "chapters.txt").write_text("\n".join(f"{int(t // 60)}:{int(t % 60):02d} {sh.spec.get('chapter')}"
                                                for sh, t in zip(shots, starts) if sh.spec.get("chapter")) + "\n")
    total = sum(durs) - 0.4 * (len(durs) - 1)
    print(f"total duration {int(total // 60)}:{total % 60:04.1f}  -> {OUT / 'paper_video.mp4'}")


if __name__ == "__main__":
    main()
