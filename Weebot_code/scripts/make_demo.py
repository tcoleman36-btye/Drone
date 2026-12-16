"""Assemble the Icarus demo video from the recorded scenes and the scored results.

  py -3.12 scripts\\make_demo.py            (from the simulation folder)

Needs: ffmpeg on PATH, Pillow, and
  video\\overlays\\results.json     written by scripts\\analyze_trials.py
  video\\overlays\\error_hist.png   written by scripts\\analyze_trials.py
  recordings\\*.mp4                 filmed with:  scripts\\run_trials.ps1 -Showcase
Edit SCENES below to change captions or order. Missing clips are skipped with a warning.
Output: video\\Icarus_demo.mp4  (1920x1080, 30 fps)
"""
import json, os, shutil, subprocess, sys, tempfile
from PIL import Image, ImageDraw, ImageFont

W, H, FPS = 1920, 1080, 30
BG, FG, DIM, ACCENT, OK, BAD = (18, 22, 30), (240, 244, 250), (150, 160, 175), (90, 170, 255), (80, 200, 120), (240, 90, 90)

TEAM = "Colby Threlkeld  -  Andrew Dana  -  Terrel Coleman  -  Tuan Van Nguyen"
ADVISOR = "Advisor: Prof. Yoon Jae Lee   |   Team 6   |   Fall 2026"

# (clip, caption, goal line)
SCENES = [
    ("recordings/trial_005_mission.mp4", "Delivery mission: 45 m route planned around 70 trees, then a vision landing",
     "GPS gets it close; the camera puts it on the pad"),
    ("recordings/trial_001_vision.mp4", "Vision landing: search, align, funnel-gated descent",
     "Goals: landing error <= 10 cm, on-pad >= 90%, 0 crashes"),
    ("recordings/trial_002_baseline.mp4", "Baseline: GPS-only descent (2 m typical GPS error)",
     "Goal: >= 5x lower error than open-loop descent"),
    ("recordings/trial_003_wind.mp4", "Robustness: wind and dim light",
     "Goal: mean error <= 15 cm with wind and dim light"),
    ("recordings/trial_004_lostpad.mp4", "Safety: pad covered mid-descent, drone hovers, then resumes",
     "Goal: hover / abort within 1 s in 100% of forced tests"),
]

GOALS_CARD = [
    "Landing error: mean <= 10 cm, >= 90% of trials within 10 cm",
    "On-pad success rate >= 90% (1-2 m start offset)",
    "Improvement: >= 5x lower error than open-loop descent",
    "Acquisition: pad detected <= 3 s after search starts",
    "Landing time <= 20 s from acquisition to touchdown",
    "Safety: 0 crashes; lost pad -> hover within 1 s",
    "Robustness: mean error <= 15 cm with wind and dim light",
]


def font(size, bold=False):
    names = (["segoeuib.ttf", "arialbd.ttf", "DejaVuSans-Bold.ttf"] if bold
             else ["segoeui.ttf", "arial.ttf", "DejaVuSans.ttf"])
    dirs = ["C:/Windows/Fonts", "/usr/share/fonts/truetype/dejavu", "/usr/share/fonts/truetype/liberation", ""]
    for n in names:
        for d in dirs:
            try:
                return ImageFont.truetype(os.path.join(d, n) if d else n, size)
            except OSError:
                pass
    return ImageFont.load_default()


def canvas():
    im = Image.new("RGB", (W, H), BG)
    d = ImageDraw.Draw(im)
    d.rectangle([0, 0, 14, H], fill=ACCENT)
    return im, d


def card_title():
    im, d = canvas()
    d.text((140, 330), "ICARUS", font=font(170, True), fill=FG)
    d.text((148, 540), "Low-cost autonomous delivery drone with vision-guided precision landing",
           font=font(44), fill=ACCENT)
    d.text((148, 640), "Simulation demo: did we meet our goals?", font=font(40), fill=FG)
    d.text((148, 880), TEAM, font=font(30), fill=DIM)
    d.text((148, 930), ADVISOR, font=font(30), fill=DIM)
    return im


def card_goals():
    im, d = canvas()
    d.text((140, 100), "Our goals", font=font(80, True), fill=FG)
    y = 260
    for g in GOALS_CARD:
        d.ellipse([150, y + 14, 178, y + 42], outline=ACCENT, width=4)
        d.text((210, y), g, font=font(46), fill=FG)
        y += 100
    return im


def card_results(results):
    im, d = canvas()
    d.text((140, 70), "Results", font=font(80, True), fill=FG)
    y = 210
    d.text((150, y), "Goal", font=font(32, True), fill=DIM)
    d.text((1180, y), "Measured", font=font(32, True), fill=DIM)
    d.text((1420, y), "Target", font=font(32, True), fill=DIM)
    d.text((1700, y), "Met", font=font(32, True), fill=DIM)
    y += 60
    step = min(72, (H - y - 80) // max(1, len(results)))
    for r in results:
        d.text((150, y), r["goal"], font=font(36), fill=FG)
        d.text((1180, y), str(r["value"]), font=font(36), fill=FG)
        d.text((1420, y), str(r["target"]), font=font(36), fill=DIM)
        d.text((1700, y), "YES" if r["met"] else "NO", font=font(36, True), fill=OK if r["met"] else BAD)
        y += step
    return im


def card_text(title, lines):
    im, d = canvas()
    d.text((140, 330), title, font=font(90, True), fill=FG)
    y = 500
    for l in lines:
        d.text((148, y), l, font=font(40), fill=DIM)
        y += 70
    return im


def caption_overlay(caption, goal):
    im = Image.new("RGBA", (W, H), (0, 0, 0, 0))
    d = ImageDraw.Draw(im)
    d.rectangle([0, H - 170, W, H], fill=(10, 14, 22, 200))
    d.text((60, H - 150), caption, font=font(46, True), fill=FG)
    d.text((60, H - 85), goal, font=font(34), fill=ACCENT)
    return im


def run(cmd):
    subprocess.run(cmd, check=True, stdout=subprocess.DEVNULL, stderr=subprocess.PIPE)


ENC = ["-c:v", "libx264", "-preset", "veryfast", "-crf", "20", "-pix_fmt", "yuv420p", "-r", str(FPS), "-an"]


def still_clip(img, seconds, out, tmp):
    """Encode a still image (a title or results card) as a `seconds`-long clip."""
    p = os.path.join(tmp, os.path.basename(out) + ".png")
    img.save(p)
    run(["ffmpeg", "-y", "-loop", "1", "-i", p, "-t", str(seconds)] + ENC + [out])


def scene_clip(src, caption, goal, out, tmp):
    """Letterbox a recorded scene to 1920x1080 and burn in its caption bar.

    Every clip is re-encoded with the same ENC settings, so they can be joined with
    FFmpeg's concat demuxer without another re-encode.
    """
    ov = os.path.join(tmp, os.path.basename(out) + "_cap.png")
    caption_overlay(caption, goal).save(ov)
    fc = (f"[0:v]scale={W}:{H}:force_original_aspect_ratio=decrease,pad={W}:{H}:(ow-iw)/2:(oh-ih)/2:color=0x121620[v];"
          f"[v][1:v]overlay=0:0")
    run(["ffmpeg", "-y", "-i", src, "-i", ov, "-filter_complex", fc] + ENC + [out])


def main():
    if not shutil.which("ffmpeg"):
        sys.exit("ffmpeg not found on PATH")
    results = []
    if os.path.exists("video/overlays/results.json"):
        results = json.load(open("video/overlays/results.json"))
    else:
        print("note: video/overlays/results.json missing; results card skipped (run analyze_trials.py first)")

    tmp = tempfile.mkdtemp()
    parts = []

    def add(name):
        parts.append(os.path.join(tmp, name))
        return parts[-1]

    still_clip(card_title(), 5, add("00_title.mp4"), tmp)
    still_clip(card_goals(), 8, add("01_goals.mp4"), tmp)
    for i, (clip, cap, goal) in enumerate(SCENES, start=2):
        if os.path.exists(clip):
            scene_clip(clip, cap, goal, add(f"{i:02d}_scene.mp4"), tmp)
        else:
            print("warning: missing", clip, "(skipped)")
    if results:
        still_clip(card_results(results), 12, add("20_results.mp4"), tmp)
    hist = "video/overlays/error_hist.png"
    if os.path.exists(hist):
        im, d = canvas()
        d.text((140, 60), "Landing error: vision vs open loop", font=font(64, True), fill=FG)
        h = Image.open(hist).convert("RGB")
        h.thumbnail((W - 300, H - 260))
        im.paste(h, ((W - h.width) // 2, 200))
        still_clip(im, 8, add("21_hist.mp4"), tmp)
    still_clip(card_text("Beyond the simulation", [
        "Cost: $244 bill of materials vs $250 cap (slide 17)",
        "On-board vision speed, delay and flight time: measured in bench tests on the real airframe",
        "Next: build the 3-inch quad and repeat these trials on hardware"]), 8, add("30_next.mp4"), tmp)

    lst = os.path.join(tmp, "list.txt")
    with open(lst, "w") as f:
        for p in parts:
            f.write("file '" + p.replace("\\", "/") + "'\n")
    os.makedirs("video", exist_ok=True)
    out = "video/Icarus_demo.mp4"
    run(["ffmpeg", "-y", "-f", "concat", "-safe", "0", "-i", lst, "-c", "copy", out])
    print("wrote", out)


if __name__ == "__main__":
    main()
