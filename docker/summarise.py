"""Summarise the simulator's JSON lines and the ROS tracks: tables, figure and result line."""
import json
import statistics as st
import sys
from collections import defaultdict
from pathlib import Path

import matplotlib.pyplot as plt

PAPER = {5: 4.0, 10: 6.3, 25: 14.0, 50: 21.5}  # Fig. 13, mean over the fleets, read by eye


def improvements(rows, variant):
    base = {(r["roadmap"], r["agents"], r["seed"], r["delay"]): r["sum_t"] for r in rows if r["variant"] == "adg"}
    out = []
    for r in rows:
        key = (r["roadmap"], r["agents"], r["seed"], r["delay"])
        if r["variant"] == variant and r["sum_t"] and base.get(key):
            out.append((r, 100 * (base[key] - r["sum_t"]) / base[key]))
    return out


def table(pairs, field):
    groups = defaultdict(list)
    for r, value in pairs:
        groups[(r[field], r["delay"])].append(value)
    for key in sorted(groups):
        v = groups[key]
        print(f"  {field}={key[0]!s:10} delay={key[1]:3d} n={len(v):3d} mean {st.mean(v):6.2f} % sd {st.pstdev(v):5.2f} min {min(v):6.2f}")


def main():
    out = Path(sys.argv[1])
    rows, failed = [], []
    for name in sys.argv[2:]:
        for line in (out / name).read_text().splitlines():
            r = json.loads(line)
            (failed if "plan_failed" in r else rows).append(r)
    print(f"[sim] plans not usable: {len(failed)}", sorted({(f['roadmap'], f['agents'], f['plan_failed']) for f in failed}))
    clean = True
    for variant in ("adg", "released", "corrected"):
        sel = [r for r in rows if r["variant"] == variant]
        outcome = defaultdict(int)
        for r in sel:
            outcome[r["outcome"][:60]] += 1
        bf = [b for r in sel for b in r["bf"]]
        wrong = sum(b[3] is None or b[2] is None or abs(b[2] - b[3]) > 0.05 for b in bf)
        bad = {k: sum(bool(r[k]) for r in sel) for k in ("clashes", "cycles", "broken_order", "worse", "near_one", "not_optimal", "flaw_calls")}
        print(f"[sim] {variant}: {len(sel)} runs, outcome {dict(outcome)}, optimisations {sum(r['opt_calls'] for r in sel)}, "
              f"switched dependencies {sum(r['switched'] for r in sel)}, runs with {bad}, max model gap "
              f"{max(r['max_gap'] for r in sel):.4f} s, brute force {len(bf) - wrong}/{len(bf)} equal "
              f"({sum(b[1] is not None and b[2] < b[1] - 0.05 for b in bf)} with a gain, up to {max([b[0] for b in bf] or [0])} switches)")
        if variant == "released":
            clean = set(outcome) == {"ok"} and not wrong and not any(bad[k] for k in ("clashes", "cycles", "broken_order", "worse"))
    fig, ax = plt.subplots(1, 3, figsize=(15, 4.3))
    for variant, colour in (("released", "tab:blue"), ("corrected", "tab:orange")):
        pairs = improvements(rows, variant)
        print(f"[sim] improvement over ADG, {variant} (finished runs only)")
        table(pairs, "agents")
        table(pairs, "roadmap")
        by = defaultdict(list)
        big = [(r, v) for r, v in pairs if r["agents"] >= 30] or pairs
        for r, v in big:
            by[r["delay"]].append(v)
        xs = sorted(by)
        for x in xs:
            print(f"  FLEETS delay={x:3d} n={len(by[x]):3d} mean {st.mean(by[x]):6.2f} % sd {st.pstdev(by[x]):5.2f}, negative runs {sum(v < 0 for v in by[x])}, paper about {PAPER.get(x)}")
        ax[0].errorbar(xs, [st.mean(by[x]) for x in xs], [st.pstdev(by[x]) for x in xs], marker="o", capsize=3, color=colour, label=variant)
    ax[0].plot(list(PAPER), list(PAPER.values()), "k--", label="paper Fig. 13 (by eye)")
    ax[0].set(xlabel="delay [s]", ylabel="improvement over ADG [%]", title="Our simulator, mean and 1 sd over runs")
    ax[0].legend()
    times = defaultdict(list)
    for r in rows:
        if r["variant"] == "released":
            times[r["agents"]] += list(zip(r["opt_s"], r["solver_s"]))
    times = {n: values for n, values in times.items() if values}
    for n in sorted(times):
        total, solver = zip(*times[n])
        print(f"[sim] optimise() with {n} agents: calls {len(total)}, mean {st.mean(total):.3f} s, median {st.median(total):.3f}, max {max(total):.2f}; CBC only mean {st.mean(solver):.3f}, max {max(solver):.2f}")
    keys = sorted(times)
    if keys:
        ax[1].boxplot([[t for t, _ in times[n]] for n in keys], showfliers=False)
        ax[1].set_xticks(range(1, len(keys) + 1), keys)
        ax[1].axhline(1, color="k", ls="--")
    ax[1].set(xlabel="agents", ylabel="time of optimize() [s]", yscale="log", title="Optimiser time, H = 5 s")
    tracks = sorted(out.glob("ros_*.json"))
    ros_ok = bool(tracks)
    for path in tracks:
        data = json.loads(path.read_text())
        ros_ok &= data["ok"]
        print("[ros]", {k: v for k, v in data.items() if k not in ("track", "starts", "goals")})
        for i in range(data["agents"] if path == tracks[-1] else 0):
            ax[2].plot([t[i + 1][0] for t in data["track"]], [t[i + 1][1] for t in data["track"]], lw=1)
            ax[2].plot(*data["goals"][i], "s", ms=4, color=ax[2].lines[-1].get_color())
        ax[2].set(aspect="equal", title=f"ROS launch: {data['roadmap']}, {data['agents']} agents", xlabel="x [m]", ylabel="y [m]")
    fig.tight_layout()
    fig.savefig(out / "summary.png", dpi=110)
    print(f"[demo] ROS arrival and distance: {'ok' if ros_ok else 'NOT ok'}; released code in the simulator: {'clean' if clean else 'NOT clean'}")
    print("[demo] RESULT:", "PASS" if ros_ok and clean else "FAIL")
    return 0 if ros_ok and clean else 1


if __name__ == "__main__":
    sys.exit(main())
