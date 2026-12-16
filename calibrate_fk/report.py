"""Calibration report: REPORT.md, SLIDES.pptx and figures/ from result.json and the recordings (no new fit).

Every session gets the same sections, figures, tables and slides; what a session does not have (held-out points, a
second tool position, a simulated truth) is left out. Numbers and captions are computed from the session.
"""

from __future__ import annotations

import argparse
import json
import os
import sys
from pathlib import Path

import numpy as np

from calibrate_fk import session as S
from calibrate_fk.chain import Chain

DOCS = S.REPO / "docs" / "figures"
SCHEMATIC = S.REPO / "imgs" / "schematics" / "socket_metrics_schematic.png"


def mm(x, nd=2):
    return "–" if x is None else f"{x:.{nd}f}".replace("-", "−")


def signed(x, nd=2):
    v = round(x, nd)
    return f"{'+' if v > 0 else '−' if v < 0 else ''}{abs(v):.{nd}f}"


def drop(a, b):
    return f"{'−' if b <= a else '+'}{abs(1 - b / a) * 100:.0f} %"


class Tables:
    """The tables and one-line readings shared by report and slides."""

    def __init__(self, r: dict, chain: Chain):
        self.r, self.chain = r, chain
        self.n, self.c = r["nominal"]["mean"], r["calibrated"]["mean"]
        self.positions = list(r["nominal"]["train"])

    def joint(self, j):
        names = self.r["joints"]
        return "Sphere" if j == "ball_joint" else f"J{names.index(j) + 1}" if j in names else j

    def check(self):
        """(value, what it is) of the most independent check this session has."""
        if self.r["unseen_mean"] is not None:
            return self.r["unseen_mean"], "at tool positions left out of the fit"
        if self.c["held_out"] is not None:
            return self.c["held_out"], "on held-out points"
        return self.c["train"], "on the training points"

    def headline(self):
        key = "held_out" if self.c["held_out"] is not None else "train"
        return f"Position error drops from {mm(self.n[key], 1)} mm to {mm(self.c[key])} mm"

    def recordings(self):
        rows = [["Tool position", "Training (socket 0 + 1)", "Held out (0 + 1)"]]
        for p in self.positions:
            a, h = self.r["calibrated"]["train"][p]["n"], self.r["calibrated"]["held_out"].get(p)
            rows.append([p, f"{a[0]} + {a[1]}", f"{h['n'][0]} + {h['n'][1]}" if h else "–"])
        return rows

    def errors(self):
        r = self.r
        head = ["Mean error [mm]", "Nominal", "Calibrated"]
        held, unseen = bool(r["calibrated"]["held_out"]), bool(r["unseen_position"])
        head += (["Held out"] if held else []) + (["Not in the fit"] if unseen else []) + ["Socket distance error"]
        rows = [head]
        for p in self.positions:
            n, c = r["nominal"]["train"][p], r["calibrated"]["train"][p]
            row = [p, mm(n["mae"]), mm(c["mae"])]
            if held:
                row.append(mm(r["calibrated"]["held_out"][p]["mae"]) if p in r["calibrated"]["held_out"] else "–")
            if unseen:
                row.append(mm(r["unseen_position"][p]["mae"]))
            rows.append(row + [f"{signed(n['epsilon'])} → {signed(c['epsilon'])}"])
        row = ["Mean", mm(self.n["train"]), mm(self.c["train"])]
        row += ([mm(self.c["held_out"])] if held else []) + ([mm(r["unseen_mean"])] if unseen else [])
        rows.append(row + [f"{mm(self.n['epsilon'])} → {mm(self.c['epsilon'])}"])
        return rows

    def changes(self):
        rows = [["", "Δx, Δy, Δz [mm]", "|Δp| [mm]", "Axis tilt [°]", "Zero offset [°]"]]
        for j, d in self.r["deltas"].items():
            moving = d["type"] != "fixed"
            tilt, zero = self.tilt_zero(j, d) if moving else (None, None)
            rows.append([self.joint(j), ", ".join(signed(v) for v in d["dxyz_mm"]), mm(d["dpos_norm_mm"]),
                         mm(tilt) if moving else "–" if j == "ball_joint" else mm(d["drot_norm_deg"]), signed(zero) if moving else "–"])
        return rows

    def tilt_zero(self, j, d):
        """Rotation of the origin split into its part about the joint axis and the rest [deg]."""
        axis = next(k.axis for k in self.chain.moving if k.name == j)
        rot = np.array(d["rot_deg"])
        return float(np.linalg.norm(rot - (rot @ axis) * axis)), float(rot @ axis)

    def largest(self):
        robot = {j: d for j, d in self.r["deltas"].items() if d["type"] != "fixed"}
        p = max(robot, key=lambda j: robot[j]["dpos_norm_mm"])
        z = max(robot, key=lambda j: abs(self.tilt_zero(j, robot[j])[1]))
        t = max(robot, key=lambda j: self.tilt_zero(j, robot[j])[0])
        return [("Largest shift:", f"{self.joint(p)}, {mm(robot[p]['dpos_norm_mm'])} mm."),
                ("Largest axis tilt:", f"{self.joint(t)}, {mm(self.tilt_zero(t, robot[t])[0])}°."),
                ("Largest zero offset:", f"{self.joint(z)}, {signed(self.tilt_zero(z, robot[z])[1])}°.")]

    def determined(self):
        """(number of values set by the data, all values, joints with nothing determined)."""
        d = self.r["determination"]
        values = [v for j in d for v in d[j] if v is not None]
        none = [self.joint(j) for j in d if max(v for v in d[j] if v is not None) < 0.1]
        return sum(values), len(values), none

    def limits(self):
        out = [("Base:", "where the arm is mounted cannot be seen, because the tool's place on the table is unknown. "
                         f"{self.joint(self.r['joints'][0])} stays nominal."),
               ("Flange orientation:", "only the sphere's position is seen, so the tool orientation is not checked."),
               ("Best fit, not separate measurements:", "neighbouring joints can share a change. Use all values together.")]
        return out

    def next_steps(self):
        out = []
        if len(self.positions) < 3:
            out.append("Record more tool positions, spread over the workspace, and calibrate again.")
        if self.r["suspicious"]:
            out.append("Look at the suspicious points and calibrate again without the bad ones.")
        out += ["Load the calibrated URDF, or apply the deltas to the robot description.",
                "Check it on the robot: touch one point from several postures."]
        return out


class Report:
    def __init__(self, r, t: Tables, out: Path, result: Path, titles):
        self.r, self.t, self.out, self.result, self.titles = r, t, out, result, titles

    def rel(self, p):
        return os.path.relpath(p, self.out)

    def table(self, rows, bold_last=False):
        lines = ["| " + " | ".join(str(c).replace("|", "\\|") for c in row) + " |" for row in rows]
        if bold_last:
            lines[-1] = "| " + " | ".join(f"**{c}**" for c in rows[-1]) + " |"
        return [lines[0], "|" + "---|" * len(rows[0])] + lines[1:] + [""]

    def fig(self, name, alt):
        return [f"![{alt}](figures/{name}.png)", ""]

    def markdown(self) -> str:
        r, t = self.r, self.t
        value, what = t.check()
        L = [f"# {r['robot']}: kinematics calibration", "",
             f"Report of session `{r['session']}` ({r['date']}), generated by `calibrate.sh`"
             + ("; `SLIDES.pptx` shows the same results" if self.titles else "") + ". Joints: "
             + ", ".join(f"J{i + 1} = `{j}`" for i, j in enumerate(r["joints"])) + ".", ""]
        L += [f"**Main result.** The mean position error of the sphere goes from **{mm(t.n['train'])} mm** (nominal URDF) to "
              f"**{mm(t.c['train'])} mm** (calibrated). It is {mm(value)} mm {what}.", ""]
        if "simulation" in r:
            s = r["simulation"]
            L += [f"**Simulated recordings.** Against the simulated arm's true geometry the error goes from {mm(s['nominal_mm'])} mm "
                  f"to {mm(s['calibrated_mm'])} mm ({s['poses']} new poses, up to the base mount).", ""]
        if r["warnings"]:
            L += ["**Warnings**", ""] + [f"- {w}" for w in r["warnings"]] + [""]
        if self.titles:
            L += ["## Slide plan", ""] + self.table([["#", "Slide"]] + [[i + 1, x] for i, x in enumerate(self.titles)])
        L += ["---", "", "## 1. Method", ""]
        L += [f"![Socket metrics]({self.rel(SCHEMATIC)})", "",
              f"A sphere on `{r['flange']}` is held in two sockets, {r['socket_distance_mm']:g} mm apart, from many postures. With a correct "
              "URDF every posture gives the same sphere centre per socket, and the two centres are the right distance apart.", "",
              "$$", r"\boldsymbol\theta^{*} = \arg\min_{\boldsymbol\theta} \sum_{p}\Big[\tfrac{1}{N_p}\sum_{s,i}\lVert \mathbf{x}(\mathbf{q}_{p,s,i};"
              r"\boldsymbol\theta)-\boldsymbol\mu_{p,s}\rVert^2 + (\lVert\boldsymbol\mu_{p,0}-\boldsymbol\mu_{p,1}\rVert - d)^2\Big] + P\,\lambda\,"
              r"\lVert\boldsymbol\theta-\boldsymbol\theta_{\text{nominal}}\rVert^2", "$$", "",
              rf"$\boldsymbol\theta$: origin (xyz, rpy) of every joint, and the sphere's place on the flange; $p$: tool position, $s$: socket, "
              rf"$\boldsymbol\mu$: mean of the predicted centres, $d$: socket distance, $\lambda$ = {r['regularizer']:g}.", "",
              "**Position error**: mean distance of the predicted sphere centres to their socket centre. Held-out points were not used in "
              "the fit; they are measured from the socket centre of the training points.", "", "---", ""]
        L += ["## 2. Recordings", ""] + self.table(t.recordings())
        L += self.fig("poses", "Recorded postures per tool position") + self.fig("joint_ranges", "Recorded range of every joint")
        L += ["---", "", "## 3. Results", "", "### 3.1 Position error", ""] + self.table(t.errors(), bold_last=True)
        if r["unseen_position"]:
            L += ["*Not in the fit*: the calibration is repeated without that tool position, then predicts it. This is the error to expect "
                  "elsewhere in the workspace.", ""]
        L += self.fig("errors", "Mean position error per tool position")
        L += self.fig("sockets", "Predicted sphere positions around the socket centres, nominal and calibrated")
        L += ["### 3.2 Every point", ""] + self.fig("point_errors", "Error of every point after calibration")
        if r["suspicious"]:
            L += self.table([["Suspicious point", "Socket", "Row in the CSV", "Error [mm]"]]
                            + [[s["position"], s["socket"], s["point"], mm(s["error_mm"])] for s in r["suspicious"]])
        else:
            L += ["No point stands out.", ""]
        L += ["### 3.3 Parameter changes", "", "Calibrated minus nominal, per joint origin:", ""] + self.table(t.changes())
        L += [f"- **{a}** {x}" for a, x in t.largest()] + [""]
        L += [f"Files: [`{self.rel(self.result)}/`]({self.rel(self.result)}/) holds `calibrated.urdf` (the robot's URDF with the new origins) "
              "and `kinematic_params.yaml` (origin = nominal + `dxyz_m`, `drpy_rad`).", ""]
        got, total, none = t.determined()
        L += ["### 3.4 What the data determines", "", *self.fig("determination", "Share of every value set by the data"),
              f"1: set by the data. 0: not visible, stays at the nominal value. About 0.5: shared with a neighbouring joint. In total "
              f"{got:.0f} of {total} values are determined" + (f"; nothing is on {', '.join(none)}" if none else "") + ".", "",
              "### 3.5 Convergence", "", *self.fig("convergence", "Error per iteration"), f"{r['iterations']} iterations.", ""]
        L += ["### 3.6 Each tool position", ""]
        for p in t.positions:
            L += self.fig(f"position_{p}", f"Socket spread and distance, {p}")
        L += ["---", "", "## 4. Limits and next steps", "", "**Limits**", ""] + [f"- **{a}** {x}" for a, x in t.limits()]
        L += ["", "**Next steps**", ""] + [f"{i + 1}. {x}" for i, x in enumerate(t.next_steps())] + [""]
        return "\n".join(L)


def make_report(session: Path, result: Path, out: Path) -> list[Path]:
    from calibrate_fk.report_figures import Figures
    r = json.loads((result / "result.json").read_text())
    chain = Chain.from_urdf(session / "model" / "arm.urdf")
    train = {}
    for p in r["nominal"]["train"]:                    # the split of the fit, not a new one
        data, rows = S.read_position(session / "recordings" / p, chain), r["split"][p]
        train[p] = list(data) if rows is None else [d[k["train"]] for d, k in zip(data, rows)]
        if [len(d) for d in train[p]] != r["nominal"]["train"][p]["n"]:
            raise S.SessionError(f"recordings/{p} changed after the calibration: run calibrate.sh --tag NAME")
    t = Tables(r, chain)
    Figures(r, chain, train, out / "figures").all()
    titles, written = [], [out / "REPORT.md"]
    try:
        from calibrate_fk.report_slides import Slides
    except ImportError as e:
        print(f"no slides ({e}): install python-pptx into the calibration Python")
    else:
        titles = Slides(r, t, out / "figures", result.name).build(out / "SLIDES.pptx")
        written.append(out / "SLIDES.pptx")
    (out / "REPORT.md").write_text(Report(r, t, out, result, titles).markdown())
    return written


def main(argv=None):
    ap = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    ap.add_argument("--session", required=True)
    ap.add_argument("--result", required=True)
    ap.add_argument("--out", required=True)
    a = ap.parse_args(argv)
    try:
        make_report(Path(a.session).resolve(), Path(a.result).resolve(), Path(a.out).resolve())
    except S.SessionError as e:
        print(f"error: {e}", file=sys.stderr)
        return 2
    return 0


if __name__ == "__main__":
    sys.exit(main())
