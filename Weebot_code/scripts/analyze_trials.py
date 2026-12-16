"""Score simulation trials against the Icarus goals (slide 11).

Usage:  python scripts/analyze_trials.py logs/trials.csv [--out video/overlays]

CSV columns (one row per trial):
  trial, controller (vision|baseline), start_offset_m, wind (0/1), dim_light (0/1),
  landing_error_cm, acq_time_s, landing_time_s, crash (0/1),
  forced_lost_pad (0/1), abort_time_s   (abort_time_s only for forced_lost_pad=1)
"""
import argparse, json, os
import pandas as pd

PAD_BOUND_CM = 10.0  # per-trial bound that keeps the body footprint on the 30 cm pad


def check(name, value, ok, target):
    """One row of the score table: goal label, measured value, target text, and pass/fail."""
    return {"goal": name, "value": value, "target": target, "met": bool(ok)}


def main():
    """Score a trials CSV and write results.json and error_hist.png to --out.

    Vision trials are split three ways: nominal (calm, pad visible), stress (wind or dim light)
    and forced (pad covered mid-descent). Accuracy goals use only the nominal set; nominal
    trials that start at 1 m also form the smaller MVP set. Baseline (GPS-only) trials are used
    only for the improvement ratio. Mission rows are ignored.
    """
    ap = argparse.ArgumentParser()
    ap.add_argument("csv")
    ap.add_argument("--out", default="video/overlays")
    a = ap.parse_args()
    os.makedirs(a.out, exist_ok=True)

    df = pd.read_csv(a.csv)
    v = df[df.controller == "vision"]
    b = df[df.controller == "baseline"]
    nominal = v[(v.forced_lost_pad == 0) & (v.wind == 0) & (v.dim_light == 0)]
    stress = v[(v.forced_lost_pad == 0) & ((v.wind == 1) | (v.dim_light == 1))]
    forced = v[v.forced_lost_pad == 1]

    res = []
    mvp = nominal[nominal.start_offset_m <= 1.01]
    if len(mvp):
        m_err = mvp.landing_error_cm.mean()
        m_pad = (mvp.landing_error_cm <= PAD_BOUND_CM).mean() * 100
        res.append(check(f"MVP mean error, 1 m start (cm) n={len(mvp)}", round(m_err, 1), m_err <= 20, "<= 20"))
        res.append(check("MVP on-pad rate (%)", round(m_pad, 1), m_pad >= 70, ">= 70"))
    mean_err = nominal.landing_error_cm.mean()
    on_pad = (nominal.landing_error_cm <= PAD_BOUND_CM).mean() * 100
    res.append(check("Final mean error (cm)", round(mean_err, 1), mean_err <= 10, "<= 10"))
    res.append(check("Final on-pad rate (%)", round(on_pad, 1), on_pad >= 90, ">= 90"))
    if len(b):
        ratio = b.landing_error_cm.mean() / mean_err
        res.append(check("Improvement vs open loop (x)", round(ratio, 1), ratio >= 5, ">= 5"))
    acq = nominal.acq_time_s.max()
    res.append(check("Acquisition time, worst case (s)", round(acq, 2), acq <= 3, "<= 3"))
    lt = nominal.landing_time_s.max()
    res.append(check("Landing time, worst case (s)", round(lt, 1), lt <= 20, "<= 20"))
    crashes = int(v.crash.sum())
    res.append(check("Crashes", crashes, crashes == 0, "0"))
    if len(forced):
        ok_rate = (forced.abort_time_s <= 1.0).mean() * 100
        res.append(check("Lost-pad abort within 1 s (%)", round(ok_rate, 0), ok_rate == 100, "100"))
    if len(stress):
        se = stress.landing_error_cm.mean()
        res.append(check("Wind/dim-light mean error (cm)", round(se, 1), se <= 15, "<= 15"))
    res.append(check("Trial count (nominal)", len(nominal), len(nominal) >= 5, ">= 5 (10-trial plan)"))

    with open(os.path.join(a.out, "results.json"), "w") as f:
        json.dump(res, f, indent=2)
    print(f"{'Goal':44} {'Value':>8} {'Target':>12}  Met")
    for r in res:
        print(f"{r['goal']:44} {str(r['value']):>8} {r['target']:>12}  {'YES' if r['met'] else 'NO'}")

    import matplotlib
    matplotlib.use("Agg")
    import matplotlib.pyplot as plt
    fig, ax = plt.subplots(figsize=(7, 4))
    if len(b):
        ax.hist(b.landing_error_cm, bins=15, alpha=.6, label="Open-loop baseline")
    ax.hist(nominal.landing_error_cm, bins=15, alpha=.8, label="Vision controller")
    ax.axvline(PAD_BOUND_CM, color="k", ls="--", label="10 cm bound")
    ax.set_xlabel("Landing error (cm)"); ax.set_ylabel("Trials"); ax.legend()
    fig.tight_layout(); fig.savefig(os.path.join(a.out, "error_hist.png"), dpi=200)


if __name__ == "__main__":
    main()
