"""figures/*.png of the calibration report, from result.json and the recordings (see report.py)."""

from __future__ import annotations

import sys
from pathlib import Path

import matplotlib

matplotlib.use("Agg")
import matplotlib.pyplot as plt  # noqa: E402
import numpy as np  # noqa: E402
from matplotlib.patches import Circle  # noqa: E402

from calibrate_fk import session as S  # noqa: E402

sys.path.insert(0, str(S.REPO / "scripts"))

INK, MUTED, GRID, BG = "#0b0b0b", "#52514e", "#e4e3df", "#fcfcfb"
GRAY, GREEN, AMBER, ORANGE, BLUE = "#8f8e89", "#1baf7a", "#eda100", "#eb6834", "#2a6fdb"
SOCKET = (BLUE, ORANGE)


def style(ax, grid="y"):
    ax.set_facecolor(BG)
    for s in ("top", "right"):
        ax.spines[s].set_visible(False)
    ax.grid(axis=grid, color=GRID, lw=0.8)
    ax.set_axisbelow(True)
    ax.tick_params(colors=MUTED, labelsize=9)


class Figures:
    def __init__(self, result: dict, chain, train: dict, out: Path):
        self.r, self.chain, self.train, self.out = result, chain, train, Path(out)
        self.origins = {j: np.array(v) for j, v in result["origins"].items()}
        self.positions = list(train)

    def all(self):
        self.out.mkdir(parents=True, exist_ok=True)
        with plt.rc_context({"font.family": "DejaVu Sans", "text.color": INK, "axes.labelcolor": MUTED, "axes.edgecolor": INK}):
            self.poses()
            self.ranges()
            self.sockets()
            self.errors()
            self.points()
            self.convergence()
            self.determination()
        self.per_position()

    def save(self, fig, name):
        fig.savefig(self.out / f"{name}.png", dpi=170, facecolor=BG, bbox_inches="tight", pad_inches=0.12)
        plt.close(fig)

    # ------------------------------------------------------------------ recordings
    def poses(self):
        """Every recorded posture as a stick figure, one panel per tool position."""
        n = len(self.positions)
        cols = min(4, n)
        rows = -(-n // cols)
        fig = plt.figure(figsize=(4.6 * cols, 4.9 * rows) if cols > 2 else (6.5 * cols, 5.8 * rows))
        lines = {p: [np.array([self.chain.skeleton(q, self.origins) for q in s]) for s in self.train[p]] for p in self.positions}
        every = np.vstack([v.reshape(-1, 3) for s in lines.values() for v in s])
        mid, half = (every.max(0) + every.min(0)) / 2, (every.max(0) - every.min(0)).max() / 2 * 1.02
        for k, p in enumerate(self.positions):
            ax = fig.add_subplot(rows, cols, k + 1, projection="3d")
            for s, color in enumerate(SOCKET):
                for line in lines[p][s]:
                    ax.plot(*line.T, color=GRAY, lw=0.9, alpha=0.45)
                tips = lines[p][s][:, -1]
                ax.scatter(*tips.T, s=26, color=color, depthshade=False, label=f"Sphere in socket {s}")
            ax.scatter(0, 0, 0, marker="s", s=36, color=INK, depthshade=False, label="Arm base")
            for f, m in zip((ax.set_xlim, ax.set_ylim, ax.set_zlim), mid):
                f(m - half, m + half)
            ax.set_box_aspect((1, 1, 1), zoom=1.1)
            ax.view_init(22, -55)
            ax.tick_params(labelsize=7, colors=MUTED)
            for lab, f in zip("xyz", (ax.set_xlabel, ax.set_ylabel, ax.set_zlabel)):
                f(f"{lab} [m]", fontsize=8)
            ax.set_title(f"{p}: {len(lines[p][0])} + {len(lines[p][1])} poses", fontsize=11, color=INK)
        h, lab = ax.get_legend_handles_labels()
        fig.legend(h, lab, loc="lower center", ncol=3, frameon=False, fontsize=10)
        self.save(fig, "poses")

    def ranges(self):
        """Recorded range of every joint inside its limits, per tool position."""
        fig, ax = plt.subplots(figsize=(12, 4.4))
        style(ax)
        n, m = self.chain.n, len(self.positions)
        colors = plt.get_cmap("viridis")(np.linspace(0.1, 0.85, m))
        lo, hi = np.degrees(self.chain.lower), np.degrees(self.chain.upper)
        ax.bar(range(n), hi - lo, bottom=lo, width=0.86, color="#eceae5", label="URDF limits")
        for k, p in enumerate(self.positions):
            Q = np.degrees(np.vstack(self.train[p]))
            x = np.arange(n) + (k - (m - 1) / 2) * 0.8 / m
            ax.bar(x, np.ptp(Q, axis=0), bottom=Q.min(axis=0), width=0.62 / m, color=colors[k], label=p)
        ax.set_xticks(range(n), [f"J{i + 1}" for i in range(n)])
        ax.set_ylabel("Joint angle [°]")
        ax.legend(frameon=False, fontsize=9, ncol=min(5, m + 1), loc="upper center", bbox_to_anchor=(0.5, -0.08))
        self.save(fig, "joint_ranges")

    # ------------------------------------------------------------------ errors
    def local(self, origins, sockets):
        """Both sockets' points in mm around their own centre: along the socket axis, and the main direction across it."""
        x = [self.chain.sphere(q, origins) * 1e3 for q in sockets]
        c = [v.mean(axis=0) for v in x]
        u = (c[1] - c[0]) / np.linalg.norm(c[1] - c[0])
        dev = [v - m for v, m in zip(x, c)]
        w = np.linalg.svd(np.vstack([d - np.outer(d @ u, u) for d in dev]), full_matrices=False)[2][0]
        return [np.column_stack([d @ u, d @ w]) for d in dev], c, dev

    def sockets(self):
        """Predicted sphere positions around the socket centre: nominal above, calibrated below."""
        show = self.positions[:5]
        fig, axes = plt.subplots(2, len(show), figsize=(3.6 * len(show) + 0.6, 7.4), squeeze=False)
        for row, (name, origins) in enumerate((("Nominal URDF", None), ("Calibrated", self.origins))):
            data = {p: self.local(origins, self.train[p])[0] for p in show}
            lim = max(np.abs(v).max() for d in data.values() for v in d) * 1.12
            s = self.r["nominal" if origins is None else "calibrated"]["train"]
            for ax, p in zip(axes[row], show):
                style(ax, "both")
                for k, color in enumerate(SOCKET):
                    ax.scatter(*data[p][k].T, s=24, color=color, alpha=0.85, edgecolor=BG, lw=0.5, label=f"Socket {k}")
                ax.add_patch(Circle((0, 0), s[p]["mae"], fill=False, color=INK, lw=1.4, label="Mean error"))
                ax.plot(0, 0, "+", color=INK, ms=10, mew=1.6)
                ax.set(xlim=(-lim, lim), ylim=(-lim, lim), aspect="equal")
                ax.set_title(f"{p}: {s[p]['mae']:.2f} mm", loc="left", fontsize=10, color=INK)
                ax.set_xlabel("along the sockets [mm]", fontsize=8)
            axes[row][0].set_ylabel(f"{name}\nacross [mm]", fontsize=10, color=INK)
        h, lab = axes[0][0].get_legend_handles_labels()
        fig.legend(h, lab, loc="lower center", ncol=3, frameon=False, fontsize=10)
        fig.tight_layout(rect=(0, 0.045, 1, 1))
        self.save(fig, "sockets")

    def bars(self):
        """(label, color, {position: mm}) of every model and data set shown per position."""
        r = self.r
        out = [("Nominal URDF", GRAY, {p: s["mae"] for p, s in r["nominal"]["train"].items()}),
               ("Calibrated, training points", GREEN, {p: s["mae"] for p, s in r["calibrated"]["train"].items()})]
        if r["calibrated"]["held_out"]:
            out.append(("Calibrated, held-out points", BLUE, {p: s["mae"] for p, s in r["calibrated"]["held_out"].items()}))
        if r["unseen_position"]:
            out.append(("Calibrated without this position", AMBER, {p: s["mae"] for p, s in r["unseen_position"].items()}))
        return out

    def errors(self):
        fig, ax = plt.subplots(figsize=(12, 4.6))
        style(ax)
        bars = self.bars()
        for k, (label, color, values) in enumerate(bars):
            x = [i + (k - (len(bars) - 1) / 2) * 0.82 / len(bars) for i, p in enumerate(self.positions) if p in values]
            y = [values[p] for p in self.positions if p in values]
            b = ax.bar(x, y, width=0.76 / len(bars), color=color, label=label)
            ax.bar_label(b, fmt="%.2f", fontsize=8, color=INK, padding=2)
        ax.set_xticks(range(len(self.positions)), self.positions)
        ax.set_ylabel("Mean position error [mm]")
        ax.legend(frameon=False, fontsize=9, ncol=4, loc="upper center", bbox_to_anchor=(0.5, -0.08))
        self.save(fig, "errors")

    def points(self):
        """Calibrated error of every point, in recording order: single bad points stand out."""
        fig, ax = plt.subplots(figsize=(12, 4.0))
        style(ax)
        x, ticks = 0, []
        for p in self.positions:
            start = x
            for k, e in enumerate(self.r["calibrated"]["train"][p]["errors"]):
                ax.plot(np.arange(len(e)) + x, e, "o", ms=4.5, color=SOCKET[k], label=f"Socket {k}" if p == self.positions[0] else None)
                x += len(e)
            if self.r["calibrated"]["held_out"].get(p):
                for k, e in enumerate(self.r["calibrated"]["held_out"][p]["errors"]):
                    ax.plot(np.arange(len(e)) + x, e, "o", ms=5, mfc="none", color=SOCKET[k])
                    x += len(e)
            ticks.append((start + x - 1) / 2)
            x += 3
            ax.axvline(x - 2, color=GRID, lw=1)
        if self.r["calibrated"]["held_out"]:
            ax.plot([], [], "o", ms=5, mfc="none", color=MUTED, label="Held out")
        ax.set_xticks(ticks, self.positions)
        ax.set_ylim(bottom=0)
        ax.set_ylabel("Error after calibration [mm]")
        ax.legend(frameon=False, fontsize=9, ncol=3, loc="upper center", bbox_to_anchor=(0.5, -0.1))
        self.save(fig, "point_errors")

    def convergence(self):
        c = self.r["curve"]
        fig, axes = plt.subplots(1, 2, figsize=(12, 3.8))
        for ax, keys, title in ((axes[0], (("train", GREEN, "Training points"), ("held_out", BLUE, "Held-out points")), "Mean position error [mm]"),
                                (axes[1], (("epsilon", ORANGE, "Socket distance error"),), "Socket distance error [mm]")):
            style(ax)
            for key, color, label in keys:
                y = [s[key] for s in c]
                if None not in y:
                    ax.plot(y, "-o", color=color, lw=2, ms=4.5, label=label)
            ax.set_ylim(bottom=0)
            ax.set_xlabel("Iteration")
            ax.set_title(title, loc="left", fontsize=11, color=INK)
            ax.legend(frameon=False, fontsize=9)
        fig.tight_layout()
        self.save(fig, "convergence")

    def determination(self):
        """Share of every origin value that comes from the data."""
        joints = self.r["calibrated_joints"]
        M = np.array([[np.nan if v is None else v for v in self.r["determination"][j]] for j in joints], float)
        fig, ax = plt.subplots(figsize=(9, 0.52 * len(joints) + 1.0))
        cmap = matplotlib.colors.LinearSegmentedColormap.from_list("share", ["#f4f3ef", "#1baf7a"])
        ax.imshow(M, cmap=cmap, vmin=0, vmax=1, aspect="auto")
        for i in range(M.shape[0]):
            for k in range(6):
                ax.text(k, i, "–" if np.isnan(M[i, k]) else f"{M[i, k]:.2f}", ha="center", va="center", fontsize=10, color=INK)
        ax.set_xticks(range(6), ["x", "y", "z", "roll", "pitch", "yaw"])
        ax.set_yticks(range(len(joints)), [self.label(j) for j in joints])
        ax.tick_params(length=0, labelsize=10)
        for s in ax.spines.values():
            s.set_visible(False)
        ax.set_xticks(np.arange(-0.5, 6), minor=True)
        ax.set_yticks(np.arange(-0.5, len(joints)), minor=True)
        ax.grid(which="minor", color=BG, lw=2)
        ax.tick_params(which="minor", length=0)
        self.save(fig, "determination")

    def label(self, j):
        return "Sphere" if j == "ball_joint" else f"J{self.chain.names.index(j) + 1}" if j in self.chain.names else j

    def per_position(self):
        """The detailed figure of plot_mae_sigma.py for every position."""
        from plot_mae_sigma import plot_figure
        mm = self.r["socket_distance_mm"]
        for p in self.positions:
            clouds = []
            for origins in (None, self.origins):
                xy, c, dev = self.local(origins, self.train[p])
                dist = [np.linalg.norm(d, axis=1) for d in dev]
                distance = float(np.linalg.norm(c[1] - c[0]))
                clouds.append({"xy": xy, "mae": [d.mean() for d in dist], "sigma": [np.sqrt((d ** 2).mean()) for d in dist],
                               "distance": distance, "eps": distance - mm})
            plot_figure(self.r["robot"], p, clouds[0], clouds[1], mm, self.out / f"position_{p}.png")
