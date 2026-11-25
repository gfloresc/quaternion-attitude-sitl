#!/usr/bin/env python3
"""Photo sequence of a SITL recovery for the paper: frames of the follow camera at given times after
the release, cropped around the vehicle, with the time and the attitude error angle under each.

Needs the run recorded with a close camera:
  python3 scenarios/run_s2.py --controller lipschitz --angle 150 --record --follow-tau 0.01 \
      --follow-offset -3.2 -0.5 0.3 --outdir s2_fig
  python3 analysis/analyze_s2.py --scenario s2_fig
Usage: python3 analysis/figure_sequence.py [--times 0 0.15 0.3 0.45 0.6 1.0] [--crop 460]
Writes analysis/figures_paper/fig_sitl_sequence.pdf (7.16 in wide).
"""
import argparse, json, os, subprocess, sys, tempfile
from pathlib import Path

import numpy as np
from PIL import Image

os.environ.setdefault("NEWTX", "1")
sys.path.insert(0, str(Path(__file__).resolve().parent))
import figstyle as fs
import matplotlib.pyplot as plt

ROOT = Path(__file__).resolve().parents[1]


def ffmpeg():
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--scenario", default="s2_fig"); ap.add_argument("--run", default="lipschitz_150")
    ap.add_argument("--times", type=float, nargs="+", default=[0.0, 0.15, 0.3, 0.45, 0.6, 1.0])
    ap.add_argument("--crop", type=int, default=460, help="side of the square crop [px]")
    a = ap.parse_args()
    run = json.load(open(ROOT / f"logs/{a.scenario}/{a.run}_run.json"))
    video = ROOT / f"logs/{a.scenario}/{a.run}_follow.mp4"
    t0 = run["t_sim_step_approx"] - run["recordings"][0]["t_sim_start"]
    d = np.load(ROOT / f"analysis/out/{a.scenario}_{a.run}.npz")
    angle = np.degrees(2 * np.arccos(np.clip(d["Qe"][:, 0], -1, 1)))
    n = len(a.times)
    plt.rcParams["savefig.bbox"] = "standard"
    fig, axes = plt.subplots(1, n, figsize=(fs.COL2, fs.COL2 / n + 0.2))
    with tempfile.TemporaryDirectory() as tmp:
        for ax, t in zip(axes, a.times):
            png = Path(tmp) / "f.png"
            subprocess.run([ffmpeg(), "-loglevel", "error", "-y", "-ss", f"{t0 + t:.3f}", "-i", str(video), "-frames:v", "1", str(png)], check=True)
            im = Image.open(png).convert("RGB"); arr = np.asarray(im).astype(int)
            ys, xs = np.nonzero(arr.sum(axis=2) < 200)                       # the vehicle is the only dark object
            cx, cy = (xs.min() + xs.max()) // 2, (ys.min() + ys.max()) // 2
            h = a.crop // 2
            x0 = int(np.clip(cx - h, 0, im.width - a.crop)); y0 = int(np.clip(cy - h, 0, im.height - a.crop))
            ax.imshow(im.crop((x0, y0, x0 + a.crop, y0 + a.crop)), interpolation="lanczos")
            ax.set_xticks([]); ax.set_yticks([]); ax.grid(False)
            for sp in ax.spines.values():
                sp.set_linewidth(0.6)
            ax.set_xlabel(rf"$t={t:.2f}$\,s,\ \ ${np.interp(t, d['t'], angle):.0f}^\circ$", fontsize=8, labelpad=3)
    fig.subplots_adjust(left=0.003, right=0.997, top=0.995, bottom=0.14, wspace=0.03)
    out = ROOT / "analysis/figures_paper/fig_sitl_sequence.pdf"
    fig.savefig(out, dpi=400); plt.close(fig); print("wrote", out)


if __name__ == "__main__":
    main()
