#!/usr/bin/env python3
"""Composite the paper video from the recordings, ULogs, metrics and narration
(video/STYLE.md).  Deterministic: every overlay is rendered to PNG frames with PIL and
muxed with ffmpeg; TTS with Piper; captions as SRT and burned in.

Pipeline per shot (video/shots.yaml):
  card/chapter/end : PIL frames (static, with cross-dissolves added at mux time)
  formula          : LaTeX render of Eq. (43) with term highlights over a static x500 frame
  flight           : recording clip (tripod or follow camera) retimed to the sim-time window,
                     + HUD (sim clock, speed chip, controller, disturbance dot) + PiP plots
                     + lower third on first appearance
  grid             : 2x2 synchronised tiles of four recordings (same camera, same window)
  table            : results table fading in row by row
Audio: Piper narration per shot, loudness-normalised to -16 LUFS; shot durations stretch to
the narration length when longer than the video.

Outputs: video/out/paper_video.mp4, paper_video_subtitled.mp4, paper_video.srt, contact_sheet.png

Usage: python3 video/make_video.py [--shots title ch1 ...] [--draft]   (draft: 960x540, crf 28)
"""
from __future__ import annotations

import argparse, json, math, os, shutil, subprocess, sys, tempfile
from pathlib import Path

import numpy as np
import yaml
from PIL import Image, ImageDraw

HERE = Path(__file__).resolve().parent
ROOT = HERE.parent
sys.path.insert(0, str(HERE)); sys.path.insert(0, str(ROOT / "analysis"))
import overlays as ov  # noqa: E402
from pip_plots import render_pip  # noqa: E402

OUT = HERE / "out"
FRAMES = OUT / "frames"
FPS = 30
W, H = ov.W, ov.H
CTRL_DESC = {"lipschitz": ("Proposed", "Lipschitz quaternion feedback · Eq. (43)"),
             "native": ("PX4 native", "Attitude P + rate PID cascade · default x500 gains"),
             "lipschitz_ff1": ("Proposed", "Lipschitz quaternion feedback · Eq. (43), dΩ_d = 0"),
             "lipschitz_ff0": ("Proposed, no feedforward", "Eq. (43) with Ω_d = dΩ_d = 0"),
             "pd": ("PD", "Quaternion / geometric PD · same torque budget"),
             "ftsmc": ("QFTSMC", "Quaternion fixed-time sliding mode · raw sign")}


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


def ref_time(scenario, name):
    """sim time of the shot's reference instant (S1/S4: activation; S2: step; S3: start of laps)."""
    if scenario in ("s1", "s4"):
        w = np.loadtxt(ROOT / "logs" / scenario / f"{name}_wrench.csv", delimiter=",", skiprows=1)
        return float(w[0, 0])
    if scenario == "s2":
        m = json.load(open(ROOT / "analysis/out/s2_metrics.json"))
        ctrl, ang = name.rsplit("_", 1)
        return float(m[ang][ctrl]["t_step"])
    if scenario == "s3":
        m = json.load(open(ROOT / "analysis/out/s3_metrics.json"))
        ctrl, per = name.rsplit("_T", 1)
        return float(m[per][ctrl]["window"][0])
    if scenario == "s5":
        return float(json.load(open(ROOT / "analysis/out/s5_metrics.json"))[name]["t0"])
    raise KeyError(scenario)


def recording(scenario, name, camera):
    info = run_json(scenario, name)
    for r in info.get("recordings", []):
        if r["camera"] == camera:
            return r
    return None


# ───────────────────────────── narration ─────────────────────────────
def tts(text: str, wav: Path, voice: str):
    model = HERE / "voices" / f"{voice}.onnx"
    if not model.exists():
        model = HERE / "voices" / "en_US-lessac-high.onnx"
    piper = shutil.which("piper") or str(Path.home() / ".local/bin/piper")
    p = subprocess.run([piper, "-m", str(model), "-f", str(wav)], input=text, text=True, capture_output=True)
    if p.returncode != 0:
        raise RuntimeError(p.stderr[-500:])
    return wav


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
        self.audio = None
        self.audio_dur = 0.0

    def path(self, i):
        return self.dir / f"{i:05d}.png"

    def prepare_audio(self, voice):
        if not self.narr:
            return
        wav = OUT / "audio" / f"{self.id}.wav"
        wav.parent.mkdir(parents=True, exist_ok=True)
        ov_path = self.narr.get("audio_override")
        if ov_path and Path(ov_path).exists():
            shutil.copy(ov_path, wav)
        elif not wav.exists() or wav.stat().st_mtime < (HERE / "narration.yaml").stat().st_mtime:
            tts(self.narr["text"], wav, voice)
        self.audio = wav; self.audio_dur = wav_duration(wav)

    def duration(self):
        d = float(self.spec.get("duration", 0.0))
        if self.spec["kind"] in ("flight", "grid") and "window" in self.spec:
            a, b = self.spec["window"]; speed = float(self.spec.get("speed", 1.0))
            d = (b - a) / speed
            if "slowmo" in self.spec:
                sa, sb = self.spec["slowmo"]["window"]; d += (sb - sa) * (1 / self.spec["slowmo"]["speed"] - 1 / speed)
            if "angles" in self.spec:
                d *= len(self.spec["angles"])
        return max(d, self.audio_dur + 0.6)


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


def static_frames(img, duration):
    n = int(round(duration * FPS))
    for _ in range(n):
        yield img


def card_shot(shot: Shot, meta):
    s = shot.spec
    if s["kind"] == "chapter":
        img = ov.chapter_card(s["number"], s["title"], s["subtitle"])
    elif shot.id == "title":
        img = ov.title_card(meta["title_lines"], meta["authors"], meta["affiliations"], meta["chip"])
    else:
        img = ov.end_card(meta["repo"], meta["paper"], meta["contact"])
    write_frames(shot, static_frames(img, shot.duration()))


def formula_png(highlight: int | None, out: Path):
    """Eq. (43) with one term highlighted in navy (LaTeX via matplotlib)."""
    import figstyle  # noqa: F401
    import matplotlib as mpl
    import matplotlib.pyplot as plt
    if "xcolor" not in mpl.rcParams["text.latex.preamble"]:
        mpl.rcParams["text.latex.preamble"] += r"\usepackage{xcolor}"
    terms = [r"\Omega\times J\Omega - J\hat{\Omega}R_e^{\!\top}\Omega_d + J R_e^{\!\top}\dot\Omega_d",
             r"- k_1\,\mathrm{diag}(|\tilde\Omega|)\,q_e", r"- \kappa\,\tilde\Omega\sqrt{1-q_{0e}}", r"- k_3\,q_e", r"- k_4\,\tilde\Omega"]
    parts = []
    for i, t in enumerate(terms):
        parts.append(rf"{{\color[rgb]{{0.043,0.239,0.569}} {t}}}" if i == highlight else rf"{{\color[rgb]{{0.2,0.2,0.2}} {t}}}")
    tex = r"$\tau = " + " ".join(parts) + "$"
    fig = plt.figure(figsize=(14, 1.6), dpi=300)
    fig.text(0.5, 0.5, tex, ha="center", va="center", fontsize=26)
    fig.savefig(out, transparent=True, dpi=300); plt.close(fig)
    return out


def formula_shot(shot: Shot, meta):
    s = shot.spec
    bgp = HERE / s.get("background", "shots/static_x500.png")
    base = Image.open(bgp).convert("RGBA").resize((W, H)) if bgp.exists() else ov.bg()
    labels = ["feedforward", "nonlinear coupling", "vanishing damping", "restoring term", "linear damping"]
    pngs = [formula_png(i, OUT / f"formula_{i}.png") for i in [None, 0, 1, 2, 3, 4]]
    dur = shot.duration(); n = int(round(dur * FPS))
    t_hl0 = 4.0; per = 1.6  # highlights start after the first sentence, ~1.5 s each

    def frames():
        for k in range(n):
            t = k / FPS
            idx = 0 if t < t_hl0 else min(5, 1 + int((t - t_hl0) // per))
            img = base.copy()
            f = Image.open(pngs[idx]).convert("RGBA"); f.thumbnail((1700, 300))
            # formula on a translucent band in the lower third (the vehicle sits mid-frame)
            band = Image.new("RGBA", (W, 260), (247, 248, 250, 215)); img.alpha_composite(band, (0, 760))
            img.alpha_composite(f, ((W - f.width) // 2, 790))
            if idx > 0:
                d = ImageDraw.Draw(img); lab = labels[idx - 1]; fnt = ov.font(30, 600)
                d.text(((W - ov.text_width(d, lab, fnt)) / 2, 960), lab, font=fnt, fill=ov.NAVY)
            yield img
    write_frames(shot, frames())


def clip_frames(mp4: Path, t_sim_rec_start: float, t_from: float, t_to: float, speed: float, n_out: int):
    """Extract frames of a recording for sim-time window [t_from, t_to] at playback `speed`
    into a temp dir; returns list of PNG paths (length n_out)."""
    tmp = Path(tempfile.mkdtemp(dir=OUT))
    src_fps = 60.0
    out_rate = FPS * speed  # source frames per output second scaled
    ss = max(0.0, t_from - t_sim_rec_start)
    dur = (t_to - t_from)
    vf = f"fps={FPS/speed:.4f}" if speed != 1.0 else f"fps={FPS}"
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-ss", f"{ss:.3f}", "-t", f"{dur:.3f}", "-i", str(mp4),
         "-vf", vf, "-vsync", "cfr", str(tmp / "%05d.png")])
    files = sorted(tmp.glob("*.png"))
    if len(files) < n_out:  # pad with the last frame
        files += [files[-1]] * (n_out - len(files)) if files else []
    return files[:n_out], tmp


def flight_shot(shot: Shot, meta, first_seen: set):
    s = shot.spec; scenario = s["scenario"]; ctrl = s["controller"]
    suffix = (f"_T{s['period']}" if "period" in s else "") + ("_yawhold" if s.get("yawhold") else "")
    names = [f"{ctrl}_{a}" for a in s["angles"]] if "angles" in s else [ctrl + suffix]
    camera = "follow" if scenario in ("s2", "s3", "s5") else "tripod"
    a, b = s["window"]; speed = float(s.get("speed", 1.0))
    show_lt = ctrl not in first_seen; first_seen.add(ctrl)
    ov.hud_reserve_disturbance_row(CTRL_DESC[ctrl][0], scenario in ("s1", "s4"))
    images = []
    for name in names:
        rec = recording(scenario, name, camera)
        t0 = ref_time(scenario, name)
        d = npz(scenario, name)
        # pip plots
        pip_pngs = []
        for kind in s.get("pip", []):
            sig = {}
            if kind == "qe":
                sig = {ctrl: (d["t"], d["qv"])}
            elif kind == "tau":
                sig = {ctrl: (d["t_tau"], np.linalg.norm(d["tau"], axis=1))}
            elif kind == "qe4":
                for c in ["lipschitz_ff1" if ctrl == "lipschitz_ff1" else "lipschitz", "native", "pd", "ftsmc"]:
                    try:
                        dd = npz(scenario, name.replace(ctrl, c, 1)); sig[c] = (dd["t"], dd["qv"])
                    except FileNotFoundError:
                        pass
            pip_pngs.append(render_pip(sig, kind, a, b, OUT / f"pip_{shot.id}_{name}_{kind}.png"))
        # time mapping: segments with slow motion
        segs = [(a, b, speed)]
        if "slowmo" in s:
            sa, sb = s["slowmo"]["window"]; sp = float(s["slowmo"]["speed"])
            segs = [(a, sa, speed), (sa, sb, sp), (sb, b, speed)]
        for (ta, tb, sp) in segs:
            if tb <= ta:
                continue
            n = int(round((tb - ta) / sp * FPS))
            if rec is None:
                src = [None] * n
            else:
                src, tmp = clip_frames(Path(rec["file"]), rec["t_sim_start"], t0 + ta, t0 + tb, sp, n)
            for k in range(n):
                t_rel = ta + (tb - ta) * k / max(1, n)
                img = Image.open(src[k]).convert("RGBA").resize((W, H)) if src and src[k] is not None else ov.bg()
                dist = False
                if scenario in ("s1", "s4"):
                    tw, Wd = d["t_w"], d["W"]; j = np.searchsorted(tw, t_rel); dist = bool(np.abs(Wd[min(j, len(Wd) - 1)]).max() > 0.05)
                alt = None
                if s.get("hud_altitude") and "alt" in d.files:
                    alt = float(np.interp(t_rel, d["t"], d["alt"]))
                img.alpha_composite(ov.hud(t_rel if scenario != "s2" else t_rel, f"{sp:g}×" if sp != 1 else "1×", CTRL_DESC[ctrl][0], dist, alt))
                for pi, png in enumerate(pip_pngs):   # first PiP on top, following ones below
                    card = ov.pip_card(png)
                    # cursor
                    dc = ImageDraw.Draw(card); x = 10 + 60 + int((540 - 70 - 20) * (t_rel - a) / (b - a)); dc.line([x, 30, x, 250], fill=ov.TEXT2, width=1)
                    img.alpha_composite(card, (W - ov.MARGIN_X - 560, H - ov.MARGIN_Y - 300 - (len(pip_pngs) - 1 - pi) * 320))
                if show_lt and len(images) < int(4 * FPS):
                    img.alpha_composite(ov.lower_third(*CTRL_DESC[ctrl], min(1.0, len(images) / (0.4 * FPS))))
                images.append(img)
    # pad to narration
    need = int(round(shot.duration() * FPS))
    while len(images) < need and images:
        images.append(images[-1])
    write_frames(shot, iter(images))


def clip_shot(shot: Shot, meta):
    """Plain recording (e.g. the setup orbit): first `duration` seconds of the source file."""
    s = shot.spec; src = ROOT / s["source"]
    dur = shot.duration(); n = int(round(dur * FPS))
    files, tmp = clip_frames(src, 0.0, float(s.get("start", 0.0)), float(s.get("start", 0.0)) + dur, 1.0, n)
    images = (Image.open(f).convert("RGBA").resize((W, H)) for f in files)
    write_frames(shot, images)


def grid_shot(shot: Shot, meta):
    s = shot.spec; scenario = s["scenario"]; ctrls = s["controllers"]
    a, b = s["window"]; speed = float(s.get("speed", 1.0))
    segs = [(a, b, speed)]
    if "slowmo" in s:
        sa, sb = s["slowmo"]["window"]; sp = float(s["slowmo"]["speed"]); segs = [(a, sa, speed), (sa, sb, sp), (sb, b, speed)]
    tiles = {}
    for c in ctrls:
        rec = recording(scenario, c, "tripod"); t0 = ref_time(scenario, c)
        tiles[c] = (rec, t0, npz(scenario, c))
    ov.hud_reserve_disturbance_row("4 controllers")
    pip = None
    if "qe" in s.get("pip", []):
        hline = None
        if scenario == "s1":   # residual of a law without integral action under the constant bias of the schedule
            bias = np.linalg.norm(yaml.safe_load(open(ROOT / "scenarios/disturbance.yaml"))["bias"])
            k3 = yaml.safe_load(open(ROOT / "scenarios/gains.yaml"))["controllers"]["lipschitz"]["MC_QL_K3"]
            hline = (bias / k3, r"$\|\Delta_0\|/k_3$")
        pip = render_pip({c: (tiles[c][2]["t"], tiles[c][2]["qv"]) for c in ctrls}, "qe4", a, b, OUT / f"pip_{shot.id}.png", hline=hline)
    images = []
    pos = [(8, 8), (8 + 940 + 8, 8), (8, 8 + 520 + 8), (8 + 940 + 8, 8 + 520 + 8)]
    for (ta, tb, sp) in segs:
        n = int(round((tb - ta) / sp * FPS))
        srcs = {}
        for c in ctrls:
            rec, t0, d = tiles[c]
            srcs[c] = clip_frames(Path(rec["file"]), rec["t_sim_start"], t0 + ta, t0 + tb, sp, n)[0] if rec else [None] * n
        for k in range(n):
            t_rel = ta + (tb - ta) * k / max(1, n)
            img = ov.bg()
            for ci, c in enumerate(ctrls):
                tile = Image.open(srcs[c][k]).convert("RGBA").resize((940, 520)) if srcs[c][k] else Image.new("RGBA", (940, 520), (220, 220, 220, 255))
                tile.alpha_composite(ov.tile_label(CTRL_DESC[c][0]))
                img.alpha_composite(tile, pos[ci])
            d = tiles[ctrls[0]][2]; j = np.searchsorted(d["t_w"], t_rel); dist = bool(np.abs(d["W"][min(j, len(d["W"]) - 1)]).max() > 0.05)
            img.alpha_composite(ov.hud(t_rel, f"{sp:g}×" if sp != 1 else "1×", "4 controllers", dist))
            if pip:
                card = ov.pip_card(pip); dc = ImageDraw.Draw(card); x = 10 + 60 + int(450 * (t_rel - a) / (b - a)); dc.line([x, 30, x, 250], fill=ov.TEXT2, width=1)
                img.alpha_composite(card, (W - ov.MARGIN_X - 560, H - ov.MARGIN_Y - 300))
            images.append(img)
    need = int(round(shot.duration() * FPS))
    while len(images) < need:
        images.append(images[-1])
    write_frames(shot, iter(images))


def table_shot(shot: Shot, meta):
    """Results table (S1 metrics, four controllers) fading in row by row."""
    m = json.load(open(ROOT / "analysis/out/s1_metrics.json"))
    ctrls = [c for c in ["lipschitz", "native", "pd", "ftsmc"] if c in m]
    rows = [("peak |q_e| [deg]", "qv_peak_deg", "{:.1f}", min), ("max recovery [s]", "recovery_max", "{:.2f}", min),
            ("|tau| max [N m]", "tau_max", "{:.2f}", min), ("TV(tau) [N m]", "TV_tau", "{:.1f}", min),
            ("|dtau/dt| max [N m/s]", "taudot_max", "{:.0f}", min), ("position RMSE [m]", "pos_rmse", "{:.3f}", min)]
    dur = shot.duration(); n = int(round(dur * FPS))
    base = ov.bg(); d0 = ImageDraw.Draw(base)
    f_h = ov.font(30, 600); f_c = ov.font(28, 400); f_b = ov.font(28, 600); f_t = ov.font(40, 600)
    d0.text((ov.MARGIN_X + 60, 140), "Hover under torque disturbances (S1)", font=f_t, fill=ov.TEXT)
    x0 = ov.MARGIN_X + 60; colw = 300; y0 = 260
    d0.text((x0, y0), "Metric", font=f_h, fill=ov.TEXT2)
    for j, c in enumerate(ctrls):
        d0.text((x0 + 520 + j * colw, y0), CTRL_DESC[c][0], font=f_h, fill=ov.TEXT)
    d0.line([x0, y0 + 50, x0 + 520 + len(ctrls) * colw - 60, y0 + 50], fill=ov.RULE, width=2)

    def frames():
        for k in range(n):
            t = k / FPS
            img = base.copy(); d = ImageDraw.Draw(img)
            for i, (lab, key, fmt, best) in enumerate(rows):
                a = ov.ease((t - 0.6 - i * 1.2) / 0.5)
                if a <= 0:
                    continue
                vals = [m[c][key] for c in ctrls]; bv = best(vals)
                y = y0 + 80 + i * 60
                col = tuple(int(v) for v in ov.TEXT[:3]) + (int(255 * a),)
                d.text((x0, y), lab, font=f_c, fill=col)
                for j, (c, v) in enumerate(zip(ctrls, vals)):
                    d.text((x0 + 520 + j * colw, y), fmt.format(v), font=f_b if v == bv else f_c, fill=col)
            yield img
    write_frames(shot, frames())


# ───────────────────────────── assembly ─────────────────────────────
def encode_shot(shot: Shot, draft: bool):
    out = OUT / "clips" / f"{shot.id}.mp4"; out.parent.mkdir(exist_ok=True)
    dur = shot.frames / FPS
    cmd = [ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-framerate", str(FPS), "-i", str(shot.dir / "%05d.png")]
    if shot.audio:
        cmd += ["-i", str(shot.audio)]
    else:
        cmd += ["-f", "lavfi", "-i", "anullsrc=r=48000:cl=stereo"]
    cmd += ["-t", f"{dur:.3f}", "-c:v", "libx264", "-crf", "28" if draft else "18", "-preset", "veryfast" if draft else "slow",
            "-pix_fmt", "yuv420p", "-af", "apad,aresample=48000", "-ac", "2", "-c:a", "aac", "-b:a", "192k", "-shortest", str(out)]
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
    fc = ";".join(vf + af)
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error"] + inputs + ["-filter_complex", fc, "-map", prev_v, "-map", prev_a,
         "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-c:a", "aac", "-b:a", "192k", str(out)])


def srt_time(t):
    h = int(t // 3600); m = int(t % 3600 // 60); s = t % 60
    return f"{h:02d}:{m:02d}:{s:06.3f}".replace(".", ",")


def write_srt(shots, starts, path: Path):
    k = 1; lines = []
    for sh, t0 in zip(shots, starts):
        if not sh.narr:
            continue
        chunks = ov.wrap_caption(sh.narr["text"])
        dur = sh.audio_dur; per = dur / len(chunks)
        for i, c in enumerate(chunks):
            lines += [str(k), f"{srt_time(t0 + i * per)} --> {srt_time(t0 + (i + 1) * per)}", c, ""]; k += 1
    path.write_text("\n".join(lines))


def contact_sheet(shots, path: Path):
    thumbs = []
    for sh in shots:
        f = sh.path(sh.frames // 2)
        if f.exists():
            im = Image.open(f).convert("RGB"); im.thumbnail((320, 180)); thumbs.append((sh.id, im))
    cols, rows = 4, 6
    sheet = Image.new("RGB", (cols * 330 + 10, rows * 210 + 10), (247, 248, 250)); d = ImageDraw.Draw(sheet)
    for i, (name, im) in enumerate(thumbs[:cols * rows]):
        x = 10 + (i % cols) * 330; y = 10 + (i // cols) * 210
        sheet.paste(im, (x, y)); d.text((x, y + 185), name, font=ov.font(16, 600), fill=(51, 51, 51))
    sheet.save(path)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--shots", nargs="*", default=None)
    ap.add_argument("--draft", action="store_true")
    a = ap.parse_args()
    spec = yaml.safe_load(open(HERE / "shots.yaml"))
    meta = yaml.safe_load(open(HERE / "meta.yaml"))
    narr_doc = yaml.safe_load(open(HERE / "narration.yaml"))
    narration = {n["id"]: n for n in narr_doc["shots"]}
    OUT.mkdir(parents=True, exist_ok=True); FRAMES.mkdir(exist_ok=True)
    shots = [Shot(s, narration, a.draft) for s in spec["shots"] if (a.shots is None or s["id"] in a.shots)]
    shots = [s for s in shots if not (s.spec.get("optional") and not (ROOT / "analysis/out/s4_metrics.json").exists())]
    first_seen = set()
    for sh in shots:
        sh.prepare_audio(narr_doc.get("voice", "en_US-ryan-high"))
        k = sh.spec["kind"]
        print(f"[{sh.id}] {k} ({sh.duration():.1f} s)", flush=True)
        if k in ("card", "chapter"):
            card_shot(sh, meta)
        elif k == "formula":
            formula_shot(sh, meta)
        elif k == "flight":
            flight_shot(sh, meta, first_seen)
        elif k == "clip":
            clip_shot(sh, meta)
        elif k == "grid":
            grid_shot(sh, meta)
        elif k == "table":
            table_shot(sh, meta)
    clips, durs = [], []
    for sh in shots:
        c, d = encode_shot(sh, a.draft); clips.append(c); durs.append(d)
    concat_with_dissolves(clips, durs, OUT / "paper_video_raw.mp4")
    # loudness normalisation -16 LUFS
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-i", str(OUT / "paper_video_raw.mp4"), "-c:v", "copy",
         "-af", "loudnorm=I=-16:TP=-1.5:LRA=11", "-c:a", "aac", "-b:a", "192k", str(OUT / "paper_video.mp4")])
    starts = [0.0]
    for d in durs[:-1]:
        starts.append(starts[-1] + d - 0.4)
    write_srt(shots, starts, OUT / "paper_video.srt")
    run([ffmpeg(), "-y", "-hide_banner", "-loglevel", "error", "-i", str(OUT / "paper_video.mp4"),
         "-vf", f"subtitles={OUT / 'paper_video.srt'}:fontsdir={HERE / 'fonts'}:force_style='FontName=Inter,FontSize=10,PrimaryColour=&H00333333,BackColour=&H14FFFFFF,OutlineColour=&H14FFFFFF,BorderStyle=4,Outline=0,Shadow=3,Alignment=2,MarginV=12'",
         "-c:v", "libx264", "-crf", "18", "-preset", "slow", "-pix_fmt", "yuv420p", "-c:a", "copy", str(OUT / "paper_video_subtitled.mp4")])
    contact_sheet(shots, OUT / "contact_sheet.png")
    for d in OUT.glob("tmp*"):   # extracted source frames (clip_frames)
        shutil.rmtree(d, ignore_errors=True)
    total = sum(durs) - 0.4 * (len(durs) - 1)
    print(f"total duration {int(total//60)}:{total%60:04.1f}  -> {OUT/'paper_video.mp4'}")


if __name__ == "__main__":
    main()
