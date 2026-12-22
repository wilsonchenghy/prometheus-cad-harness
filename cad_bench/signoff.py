"""the sign-off a design needs before it is called done: the agent runs it, reads it, and signs it with what it
checked - it refuses to sign while a check fails. Three checks on the SolidCraft design as it is posed:

- interference: no two bodies of different occurrences overlap more than ``--tol`` mm3 (screws and their probes
  left out: a screw in an untapped motor housing is a modelling detail, not a clash);
- joint sweep: each revolute joint stepped through its limits, its child occurrence against its parent - the
  posed check alone passed an elbow that bent into its upper arm everywhere but the pose (Dec 10);
- torque: each motor-driven joint holds the worst case - everything past it stretched out level, at
  ``--payload`` kg on the tool - within its motor's rated (continuous) torque.

    python -m cad_bench.signoff DESIGN.sc --motors "J[0-3]$=DM4340,J[4-6]$=DM4310" --tool hand \\
        --payload 1.5 --statement "what I checked and why I vouch for it"

Writes DESIGN.signoff.json; exit 0 only when every check passes and a statement is given."""
import argparse
import json
import re
import sys
import time
from pathlib import Path

import numpy as np

# rated (continuous) / peak torque N m, mass kg: the makers' sheets
MOTORS = {"DM4340": (9.0, 27.0, 0.362), "DM4310": (3.0, 7.0, 0.300), "DM3507": (0.6, 1.8, 0.100),
          "DM6248": (12.0, 30.0, 0.740), "DM8009": (20.0, 40.0, 0.700),
          "MG90S": (0.08, 0.216, 0.0134), "SG90": (0.06, 0.176, 0.009)}   # (micro servos, at the horn: a rocket's
#   gimbal - TowerPro datasheets, 4.8 V stall; a linkage's lever ratio is not counted: conservative)
MOTOR_LEN = {"DM4340": 53.4, "DM4310": 46.0, "DM3507": 30.0, "DM6248": 48.0, "DM8009": 61.7, "MG90S": 22.7,
             "SG90": 22.7}   # mm, the makers' models


def _motor_type(occ, motors):
    """the motor type of a motor occurrence ("L_motor_j3" -> the rule matching joint "LJ3")"""
    m = re.match(r"(.*?)_?motor_j(\d)", occ or "")
    if not m:
        return None
    jn = f"{m.group(1)}J{m.group(2)}"
    return next((v for k, v in (motors or {}).items() if re.search(k, jn)), None)


DENSITY = 2.7e-6                                       # kg/mm3: aluminium - the worst case for a printed part


def _bodies(s):
    return [b for b in (s.execute("inspect.center_of_mass").get("bodies") or [])]


def _real(name):
    return "#probe" not in name and not name.startswith("screw_")


def _overlap(s, a, b, budget):
    r = s.execute("inspect.interference", bodies=a, against=b, ignore_thread_engagement=True, budget_s=budget)
    return [(round(i.get("volume_mm3") or 0, 1), i.get("a"), i.get("b")) for i in r.get("interferences") or []]


def _occ_bodies(bodies, occ):
    """the bodies of an occurrence: their world names end with the component's name or start with it (a placed
    part file ``link2_L_link2``, a motor instance ``L_motor_j6#1``)"""
    comp = occ.split(":")[0]
    return [b["body"] for b in bodies if _real(b["body"]) and (b["body"].endswith("_" + comp) or
                                                               b["body"].split("#")[0] == comp)]


def run(design, motors, tool, payload, tol, steps, budget, densities=(), checks=("interference", "joint_sweep", "torque"),
        rating="rated"):
    sys.path[:0] = [str(Path(__file__).resolve().parent.parent / "occ_services")]
    import scraft
    s = scraft.Session(design=Path(design))
    out = {"design": str(design), "when": time.strftime("%Y-%m-%d %H:%M"), "checks": {}}
    try:
        owner, place = {}, {}                          # (each body's part, from SolidCraft's component list - never from
        cl0 = s.execute("component.list")              #  a name suffix: names are only a convention, and a bought part's
        for c in (cl0.get("components", cl0) if isinstance(cl0, dict) else cl0) or []:   # bodies keep their file's)
            for b_ in (c.get("bodies") or []) if isinstance(c, dict) else []:
                owner[b_] = c.get("name")
            for oc in (c.get("occurrences") or []) if isinstance(c, dict) else []:
                place[c.get("name")] = np.array(oc.get("transform"), float)   # (row vectors: its last row the origin)
        bodies = [{"body": b_} for b_ in owner]
        real = [b["body"] for b in bodies if _real(b["body"])]
        # 0. every placed part is there: a linked part that failed to insert leaves its component empty - nothing
        #    to collide, nothing to weigh, so every other check passed without it (the bimanual's left wrist bracket)
        comps = s.execute("component.list")
        comps = comps.get("components", comps) if isinstance(comps, dict) else comps
        empty = [c.get("name") for c in comps or [] if isinstance(c, dict) and c.get("occurrences") and
                 c.get("features") and not c.get("bodies") and not c.get("children")]
        out["checks"]["parts_present"] = {"ok": not empty, "empty_components": empty}
        # 0b. each arm's shoulder - its first three joints (PREFIX J0, J1, J2) - has three independent axes at home:
        #    pitch, roll, yaw. Two parallel there waste a motor and the arm cannot move one way at all (the
        #    bimanual's J0 and J2 both sideways: pitch-yaw-pitch, no roll - the owner caught it, Dec 10)
        js = s.execute("joint.list")
        js = {j["name"]: j for j in (js.get("joints", js) if isinstance(js, dict) else js) if j.get("type") == "revolute"}
        bad = []
        for pre in sorted({m.group(1) for n in js for m in [re.match(r"(.*)J0$", n)] if m}):
            names = [f"{pre}J{i}" for i in range(3)]
            if not all(n in js for n in names):
                continue
            saved = {n: js[n]["values"][0]["value"] for n in names}
            for n in names:
                s.execute("parameters.change", name=n, expression="0 deg")
            j2 = s.execute("joint.list")
            j2 = {j["name"]: j for j in (j2.get("joints", j2) if isinstance(j2, dict) else j2)}
            ax = [np.array(j2[n]["frame_a"]["z"], float) for n in names]
            for i in range(3):
                for k in range(i + 1, 3):
                    if abs(float(np.dot(ax[i], ax[k]))) > 0.98:
                        bad.append(f"{names[i]} parallel to {names[k]} at home")
            for n in names:
                s.execute("parameters.change", name=n, expression=f"{saved[n]} deg")
        out["checks"]["shoulder"] = {"ok": not bad, "parallel": bad}
        # 1. the pose as saved
        t = time.time()
        if "interference" not in checks:
            budget = 0
        r = s.execute("inspect.interference", bodies=real, skip_within="occurrence", ignore_thread_engagement=True,
                      budget_s=budget) if budget else {}
        bad = [(round(i.get("volume_mm3") or 0, 1), i.get("a"), i.get("b")) for i in r.get("interferences") or []
               if (i.get("volume_mm3") or 0) > tol]
        out["checks"]["interference"] = {"ok": (not bad and not r.get("budget_exceeded")) if budget else None, "over_tol": sorted(bad)[::-1][:20],
                                         "unchecked": len(r.get("unchecked") or []), "s": round(time.time() - t)}
        # 2. each joint through its range
        occ_name = {}                                  # (occurrence id -> name, from the component list: one call,
        for c in (cl0.get("components", cl0) if isinstance(cl0, dict) else cl0) or []:   # where a joint.inspect
            for oc in (c.get("occurrences") or []) if isinstance(c, dict) else []:          # per joint cost 3.5 s -
                occ_name[oc.get("id")] = oc.get("name")                                       # 120 of a 126 s sign-off)
        joints = []
        for j in s.execute("joint.list").get("joints") or []:
            if j.get("suppressed"):
                continue
            v0 = (j.get("values") or [{}])[0]
            fa = j.get("frame_a") or {}
            joints.append({"name": j["name"], "type": j.get("type"), "limits": v0.get("limits"),
                           "a": {"occurrence_name": occ_name.get(j.get("a"), ""), "frame": fa},
                           "b": {"occurrence_name": occ_name.get(j.get("b"), ""), "frame": j.get("frame_b") or fa}})
        params = {p["name"]: p.get("expression") for p in s.execute("parameters.list").get("parameters") or []}
        sweep = []
        t = time.time()
        for j in (joints if "joint_sweep" in checks else []):
            if j.get("type") != "revolute" or not j.get("limits"):
                continue
            lo, hi = (float(v) for v in j["limits"])
            par = j["name"]                           # (the harness names a joint's parameter as the joint)
            if par not in params:
                continue
            a = [x["body"] for x in bodies if _real(x["body"]) and owner.get(x["body"]) == j["a"].get("occurrence_name", "").split(":")[0]]
            b = [x["body"] for x in bodies if _real(x["body"]) and owner.get(x["body"]) == j["b"].get("occurrence_name", "").split(":")[0]]
            if not a or not b:
                continue
            for v in np.linspace(lo, hi, steps):
                s.execute("parameters.change", name=par, expression=f"{v:.1f} deg")
                hit = [x for x in _overlap(s, a, b, 60) if x[0] > tol]
                if hit:
                    sweep.append({"joint": j.get("name"), "at_deg": round(float(v), 1), "worst": max(hit)})
            s.execute("parameters.change", name=par, expression=params[par])
        out["checks"]["joint_sweep"] = {"ok": (not sweep) if "joint_sweep" in checks else None, "clashes": sweep[:30], "s": round(time.time() - t)}
        # 3. torque: each driven joint, everything past it stretched level
        # centres: exact for the parts; a motor (a maker's model, many detailed bodies: 1.1 s each to measure, 120 of
        # a 125 s sign-off) at its sheet mass, half its length behind its face - its part file's origin, looking +z
        parts_b = [b_ for b_ in real if "motor" not in (owner.get(b_) or "")]
        com = {b["body"]: (np.array(b["center"]), b.get("volume") or 0.0)
               for b in (s.execute("inspect.center_of_mass", bodies=parts_b).get("bodies") or [])} if parts_b else {}
        for ow, T in place.items():
            if "motor" in ow and T.shape == (4, 4):
                typ_ = _motor_type(ow, motors)
                L = MOTOR_LEN.get(typ_, 46.0)
                kg = MOTORS[typ_][2] if typ_ in MOTORS else 0.30   # (a motor on no driven joint - the gripper's -
                com[ow + "#com"] = (T[3, :3] - 0.5 * L * T[2, :3], kg / DENSITY)   #  a DM-J4310's 0.30 kg)
                owner[ow + "#com"] = ow
        torque = []
        if motors:
            rules = [(re.compile(k), v) for k, v in motors.items()]
            jmap = {j.get("name"): j for j in joints if j.get("type") == "revolute"}
            children, parent_of = {}, {}
            for j in joints:
                pa = j["a"].get("occurrence_name", "").split(":")[0]
                ch = j["b"].get("occurrence_name", "").split(":")[0]
                children.setdefault(pa, []).append(ch)
                parent_of[ch] = (j.get("name"), pa)

            def subtree(c):
                out_ = [c]
                for k in children.get(c, []):
                    out_ += subtree(k)
                return out_

            mot_vol = {}                               # (a motor's bodies share its datasheet mass by volume)
            for bn, (_, v_) in com.items():
                ow = owner.get(bn, bn)
                if "motor_j" in ow and "#probe" not in bn:
                    mot_vol[ow] = mot_vol.get(ow, 0.0) + v_

            def mass_of(bn, vol):
                ow = owner.get(bn, bn)
                mm = re.match(r"(.*)motor_j(\d)", ow)
                if mm:                                 # (the motor of joint N on this side: its type's sheet mass)
                    jn = next((n for n in jmap if n.startswith(mm.group(1).rstrip("_")) and n.endswith(mm.group(2))), None)
                    typ_ = next((v for rx, v in rules if jn and rx.search(jn)), None)
                    if typ_:
                        return MOTORS[typ_][2] * vol / max(mot_vol.get(ow, vol), 1e-9)
                for rx, rho in densities:
                    if rx.search(bn) or rx.search(owner.get(bn, "")):
                        return vol * rho
                return vol * DENSITY

            for name, j in jmap.items():
                typ = next((v for rx, v in rules if rx.search(name)), None)
                if typ is None:
                    continue
                o = np.array(j["a"]["frame"]["origin"])
                z = np.array(j["a"]["frame"]["z"], float)
                z /= np.linalg.norm(z)
                ch = (j["b"]["occurrence_name"]).split(":")[0]
                comps = subtree(ch)
                m_tot, mom = 0.0, 0.0

                def reach(bname, c):
                    """the farthest the body can be from this joint's axis in ANY pose: the chain stretched straight -
                    each revolute joint's origin to the next, then to the body's centre (lengths that do not change
                    with pose). Measured in the saved pose instead, the answer moved with the display pose (an elbow
                    bent in it hid 10 % - the owner's grippers turned down showed it, Dec 10)"""
                    occ = owner.get(bname) if owner.get(bname) in comps else None
                    pts = [c]
                    while occ is not None and occ != ch:
                        jn, pa = parent_of.get(occ, (None, None))
                        if jn in jmap:
                            pts.append(np.array(jmap[jn]["a"]["frame"]["origin"]))
                        occ = pa
                    pts.append(o)
                    return sum(float(np.linalg.norm(pts[i] - pts[i + 1])) for i in range(len(pts) - 1)) / 1000.0

                for bname, (c, vol) in com.items():
                    if "#probe" in bname or owner.get(bname) not in comps:
                        continue
                    m = mass_of(bname, vol)
                    m_tot += m
                    mom += m * reach(bname, c)
                tool_d = 0.0
                if tool and any(k.endswith(tool) for k in comps):
                    tk = next(k for k in comps if k.endswith(tool))
                    tb = [(bn, c) for bn, (c, _) in com.items() if owner.get(bn) == tk]
                    if tb:
                        tool_d = max(reach(bn, c) for bn, c in tb)
                need = 9.81 * (mom + payload * tool_d)
                rated = MOTORS[typ][0]
                torque.append({"joint": name, "motor": typ, "need_Nm": round(need, 2), "rated_Nm": rated,
                               "peak_Nm": MOTORS[typ][1], "moving_kg": round(m_tot, 2),
                               "ok": need <= (MOTORS[typ][1] if rating == "peak" else rated)})
        out["checks"]["torque"] = {"ok": all(t_["ok"] for t_ in torque) if torque else None, "payload_kg": payload,
                                   "rating": rating, "pose": "fully stretched (worst case)",
                                   "joints": torque}
    finally:
        s.close()
    return out


def _views(design, poses):
    """the design from every side and in each key pose, SolidCraft's own render, on one sheet beside it"""
    import subprocess
    from PIL import Image
    t = time.time()
    base = str(design) + ".signoff"
    shots = [(f"{base}.sides.png", ["--views", "iso,front,right,back,left,top"])]
    for i, ps in enumerate(poses):
        sets = []
        for kv in [x.strip() for x in ps.split(";") if x.strip()]:
            sets += ["--set", kv]
        shots.append((f"{base}.pose{i + 1}.png", ["--views", "iso,front"] + sets))
    ok = True
    for path, args in shots:
        r = subprocess.run([sys.executable, "-m", "cad_bench.sc_shot", str(design), path, "--size", "380", *args],
                           capture_output=True, text=True, cwd=str(Path(__file__).resolve().parent.parent))
        ok = ok and r.returncode == 0 and Path(path).exists()
    if not ok:
        return {"ok": False, "s": round(time.time() - t)}
    ims = [Image.open(p) for p, _ in shots]
    W = max(i.width for i in ims)
    sheet = Image.new("RGB", (W, sum(i.height for i in ims)), "white")
    y = 0
    for im in ims:
        sheet.paste(im, (0, y))
        y += im.height
    sheet.save(base + ".png")
    return {"ok": True, "sheet": base + ".png", "s": round(time.time() - t)}


REVIEW_KEYS = ("joins", "fasteners", "gaps", "looks")


def _part_hashes(design) -> dict:
    """{part: sha1} of the design's linked part files (a mirrored *_R counts as its part)"""
    import hashlib
    import zipfile
    side = Path(str(design) + ".parts") / "linked"
    out = {}
    for f in sorted(side.glob("*.sc")) if side.exists() else []:
        try:                                       # (the part's modelling - its features and parameters - not the file's
            doc = json.loads(zipfile.ZipFile(f).read("document.json"))   # bytes: every rebuild rewrites those, and
            key = json.dumps([doc.get("features"), doc.get("params")], sort_keys=True)   # all 34 parts read "changed")
        except Exception:
            key = f.read_bytes().hex()
        out.setdefault(f.stem[:-2] if f.stem.endswith("_R") else f.stem, []).append(hashlib.sha1(key.encode()).hexdigest())
    return {"_v": "2", **{k: "".join(v) for k, v in out.items()}}


def changed_parts(design) -> list:
    """the parts whose files changed since the design was last signed (DESIGN.signed_parts.json, written on signing)"""
    bf = Path(str(design) + ".signed_parts.json")
    if not bf.exists():
        return []
    was = json.loads(bf.read_text())
    if was.get("_v") != "2":                       # (a baseline of the old byte fingerprints: no baseline)
        return []
    return sorted(k for k, v in _part_hashes(design).items() if k != "_v" and was.get(k) != v)


def approved_problems(design, changed, text) -> list:
    """a part its owner approved (DESIGN.approved.json: {"regex on part": "their words, date"}) that changed since the last
    signing without their asking: its review block needs "- owner asked: <their words>". (Dec 23: the owner had said the
    gripper's fingers "are fine, do not rework them"; a comparison sheet called them behind and they were redrawn)"""
    f = Path(str(design).rsplit(".sc", 1)[0] + ".approved.json")
    out = []
    for rx, why in (json.loads(f.read_text()) if f.exists() else {}).items():
        for part in (p for p in changed if re.search(rx, p)):
            bl = next((b for b in text.split("\n## ")[1:] if part in b.splitlines()[0]), "")
            if not re.search(r"^[-* ]*owner asked:\s*\S.{8,}", bl, re.I | re.M):
                out.append(f"{part} is APPROVED ({why}) and changed: put it back, or quote the owner asking ('owner asked:')")
    return out


def review_problems(design) -> list:
    """the design's written review, DESIGN.review.md - required to sign (the owner, Dec 19: "have the harness rule to
    jot down key thinking trace when designing" - after a frame left with 12 mm gaps between its members, a shoulder
    stepped in where it should be one surface and bare plates were signed, each one found by the owner). One "## part"
    block per part changed since the last sign-off, each answering, in a sentence of its own:
      - joins: what it touches and how (flush faces, miters, a member reaching its joint)
      - fasteners: what holds it (which screws, into what: slots, inserts, tapped holes)
      - gaps: the gaps / steps / floating bits looked for and what was found (close-up, shells hidden)
      - looks: against the reference / the professional product it should read as (one surface, fillets, palette)
    Written after the last edit (newer than the design file). -> what is missing (empty: ready to sign)"""
    rf = Path(str(design).rsplit(".sc", 1)[0] + ".review.md")
    if not rf.exists():
        return [f"no {rf.name} (one '## part' block a changed part: joins / fasteners / gaps / looks)"]
    if rf.stat().st_mtime < Path(design).stat().st_mtime:
        return [f"{rf.name} is older than the design - review the parts as built now"]
    blocks = [b for b in rf.read_text().split("\n## ")[1:] if b.strip()]
    if not blocks:
        return [f"{rf.name} has no '## part' blocks"]
    out = []
    ps = Path(str(design).rsplit(".sc", 1)[0] + ".parts.png")   # every part looked at ALONE, as built now (the owner,
    if not ps.exists() or ps.stat().st_mtime < Path(design).stat().st_mtime:   # Dec 20: "inspect piece one by one" - a
        out.append(f"no {ps.name} newer than the design: python -m cad_bench.inspect_sheet DESIGN --parts, look at "
                   "every part")                   #  wrist plate bolted to nothing, a solid base, a bare stand-in motor
        #   all passed a review written from the whole-robot views)
    ff = Path(str(design).rsplit(".sc", 1)[0] + ".fit.json")    # every pair of bodies in the assembly, and every joint
    if not ff.exists() or ff.stat().st_mtime < Path(design).stat().st_mtime:   # swept: nobody names the pairs (Dec 22:
        out.append(f"no {ff.name} newer than the design: python -m cad_bench.fit_audit DESIGN")   # signed with a yoke
    elif not json.loads(ff.read_text()).get("ok"):      # through the torso's floor, solid covers over solid beams)
        out.append(f"{ff.name} is not clean: fix each FIT / SCREW / SWEEP line, or allow it with its reason in "
                   ".fit_allow")
    mk = Path(str(design).rsplit(".sc", 1)[0] + ".make.md")     # every made part: how it is made, that it fits the
    if not mk.exists() or mk.stat().st_mtime < Path(design).stat().st_mtime:   # printer, no wall under its limit
        out.append(f"no {mk.name} newer than the design: python -m cad_bench.make_check DESIGN")
    elif "## To fix" in mk.read_text():
        out.append(f"{mk.name} lists parts that cannot be made as they are")
    st = Path(str(design).rsplit(".sc", 1)[0] + ".strength.json")   # every link at its motors' peak torque (Dec 22: an
    if not st.exists() or st.stat().st_mtime < Path(design).stat().st_mtime:   # elbow signed with a 2.5 mm web)
        out.append(f"no {st.name} newer than the design: python -m cad_bench.strength_check DESIGN --motors ...")
    elif not json.loads(st.read_text()).get("ok"):
        out.append(f"{st.name}: a link is too weak for its motor, or was not checked")
    from cad_bench import finish_check                 # (and does it look finished: the mechanism, the edges, each area
    out += finish_check.problems(design)               #  beside a finished product of its kind - Dec 22)
    heads = " ".join(b.splitlines()[0] for b in blocks)
    ch = changed_parts(design)
    out += approved_problems(design, ch, rf.read_text())
    for part in ch:                                # (every part changed since the last signing reviewed, by name: the
        if part not in heads:                      #  hollowed core went unreviewed - its shell bolted to nothing)
            out.append(f"no '## {part}' block (its part file changed since the last signing)")
    for b in blocks:
        name = b.splitlines()[0].strip()
        for k in REVIEW_KEYS:
            ln = [l for l in b.splitlines() if l.strip().lstrip("-* ").lower().startswith(k + ":")]
            if not ln or len(ln[0].split(":", 1)[1].strip()) < 12:
                out.append(f"{name}: no '{k}:' answer")
    return out


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("design")
    ap.add_argument("--motors", default="", help='"regex=MOTOR,..." matched against joint names')
    ap.add_argument("--tool", default="hand", help="the occurrence the payload hangs from (name ends with it)")
    ap.add_argument("--payload", type=float, default=0.0)
    ap.add_argument("--tol", type=float, default=20.0)
    ap.add_argument("--steps", type=int, default=7)
    ap.add_argument("--budget", type=float, default=300.0)
    ap.add_argument("--density", default="", help='"regex=g/cm3,..." by body name; the rest aluminium 2.7')
    ap.add_argument("--checks", default="torque,views",
                    help="the sign-off: torque + the views sheet (parts present always). interference / joint_sweep "
                         "are the per-round collision checks - name them to run them here too")
    ap.add_argument("--pose", action="append", default=[],
                    help='a key pose for the views sheet: "LJ3=90 deg;RJ3=90 deg" (repeat for more)')
    ap.add_argument("--rating", choices=("rated", "peak"), default="rated",
                    help="the payload held at full stretch within the motors' rated (continuous) or peak torque - the "
                         "owner's spec for the design (the bimanual: peak, as OpenArm rates its payload)")
    ap.add_argument("--statement", default="")
    ap.add_argument("--sign", action="store_true",
                    help="sign the last check run with --statement, in seconds: the checks passed and the design not "
                         "changed since (the engineer looks at the views sheet, then signs - re-running every check "
                         "only to add the statement cost 10 min, Dec 11)")
    a = ap.parse_args()
    if a.sign:
        jf = Path(str(a.design) + ".signoff.json")
        prev = json.loads(jf.read_text()) if jf.exists() else {}
        fresh = jf.exists() and jf.stat().st_mtime >= Path(a.design).stat().st_mtime
        ok_ = prev.get("passed") and prev.get("checks", {}).get("views", {}).get("ok")
        rv = review_problems(a.design)
        if not (fresh and ok_ and a.statement.strip()) or rv:
            print("NOT SIGNED: " + ("no statement" if not a.statement.strip() else
                                     "the design changed since the checks" if not fresh else
                                     "the checks did not pass" if not ok_ else "the design review: " + "; ".join(rv)))
            sys.exit(1)
        prev["statement"], prev["signed"] = a.statement.strip(), True
        jf.write_text(json.dumps(prev, indent=1))
        Path(str(a.design) + ".signed_parts.json").write_text(json.dumps(_part_hashes(a.design), indent=1))   # (the
        #   baseline the next review is held to: every part changed after it needs its block)
        print("SIGNED")
        sys.exit(0)
    motors = dict(kv.split("=", 1) for kv in a.motors.split(",") if "=" in kv)
    dens = [(re.compile(k), float(v) * 1e-6) for k, v in (kv.split("=", 1) for kv in a.density.split(",") if "=" in kv)]
    ck = tuple(a.checks.split(","))
    out = run(a.design, motors, a.tool, a.payload, a.tol, a.steps, a.budget, dens, ck, a.rating)
    if "views" in ck:                                  # (the sign-off is the engineer looking at it from every side and in
        out["checks"]["views"] = _views(a.design, a.pose)   #  its key poses, then saying pass or fail - the owner, Dec 10)
    ok = all(c.get("ok") is not False for c in out["checks"].values())
    out["passed"] = ok
    out["signed"] = bool(ok and a.statement.strip() and "torque" in ck and out["checks"].get("views", {}).get("ok"))
    #   (signs only with the views sheet made - to be looked at - and torque checked)
    out["statement"] = a.statement.strip() if ok else "NOT SIGNED: a check failed - fix it, then run again"
    Path(str(a.design) + ".signoff.json").write_text(json.dumps(out, indent=1))
    for k, c in out["checks"].items():
        print(f"{k:13s} {'PASS' if c.get('ok') else ('skipped' if c.get('ok') is None else 'FAIL')}")
    for t_ in out["checks"].get("torque", {}).get("joints", []):
        print(f"   {t_['joint']:5s} {t_['motor']:7s} needs {t_['need_Nm']:5.2f} N m of {t_['rated_Nm']} rated "
              f"({t_['peak_Nm']} peak), moving {t_['moving_kg']} kg  {'ok' if t_['ok'] else 'OVER'}")
    for k in ("over_tol",):
        for x in out["checks"]["interference"].get(k, [])[:8]:
            print("   clash", x)
    for x in out["checks"].get("parts_present", {}).get("empty_components", []):
        print("   empty (a part that failed to insert):", x)
    for x in out["checks"]["joint_sweep"].get("clashes", [])[:8]:
        print("   sweep", x)
    if out["checks"].get("views", {}).get("sheet"):
        print("   views sheet (look at it before signing):", out["checks"]["views"]["sheet"])
        try:                                           # (and every part alone: the review is written from it)
            from cad_bench.inspect_sheet import sheet as _sheet
            print("   parts sheet (every part alone - look at each):", _sheet(a.design, parts=True))
        except Exception as e_:
            print("   parts sheet failed:", e_)
    for x in review_problems(a.design):                # (the review is required to sign: say now what it lacks)
        print("   review:", x)
    print("SIGNED" if out["signed"] else "NOT SIGNED")
    sys.exit(0 if out["signed"] else 1)


if __name__ == "__main__":
    main()
