"""
The check plan: which checks a design is held to, by what it is FOR.

One harness serves designs that want different things: a mechanism that must work (a leader arm, a robot dog), a first
working version (an MVP), a styled surface (a helmet, a car body). Holding every design to every check makes each new
check a risk to the designs it was not written for. This module is the one table that says, per check, what it reads,
which family it belongs to and how it counts for each intent, so that

  - a program states its intent once (``INTENT = "mechanism" | "mvp" | "styled"``, or a tuple of them) and may override
    single checks with a reason (``CHECKS = {"fastening": "advisory: the cap is held by its thread"}``);
  - every feedback item is attributed to the check that raised it (``by_check``), so a change to one check can be
    measured on every reference design (``python -m cad_bench.check_matrix``): the proof that it did not degrade another;
  - a check that does not apply is ADVISORY (still printed, never blocks) or OFF (not run where the runner has a
    switch for it: saves the time), never silently dropped.

No INTENT = "mechanism" = every check blocks, exactly as before this module existed.

Levels: "block" (in ``feedback``; the round is not clean), "advisory" (in ``advisory``; shown, does not block),
"off" (not run / not shown; listed in ``plan.off`` so the summary says what was not checked).
Checks of the groups "validity" and "fit" can never be turned down: an invalid solid or two parts in the same space is
wrong for every intent.
"""

from __future__ import annotations

import ast
import copy
from dataclasses import dataclass, field
from typing import Any, Callable, Dict, List, Optional, Tuple

LEVELS = ("block", "advisory", "off")
LOCKED_GROUPS = ("validity", "fit")


@dataclass(frozen=True)
class Check:
    id: str
    group: str
    keys: Tuple[str, ...]            # result keys its feedback is read from ("function.attachment" = a sub-key)
    what: str
    flag: Optional[str] = None       # runner job switch (job[flag] = False skips the work), where one exists
    full_only: bool = False          # runs in the full tier only
    default: str = "block"           # the level with no INTENT / CHECKS: "advisory" for a looks measure (it informs
                                     # every design; CHECKS = {"edge_breaks": "block"} makes it count)


# The order is the order of the report. A new check gets a row here (tests/test_check_plan.py fails if check_feedback
# reads a result key that no row owns).
REGISTRY: Tuple[Check, ...] = (
    Check("spec", "validity", ("spec_report",), "SPEC sizes / counts met"),
    Check("solids", "validity", ("model_solid_count", "model_is_valid", "model_inverted_solids", "parts"),
          "one valid solid per part"),           # ("parts": each part's solid count and validity)
    Check("mesh", "validity", ("nonmanifold_parts", "nonmanifold_where"), "every part meshes closed"),
    Check("size_limit", "validity", ("skipped_checks",), "model within the part limit of the assembly checks"),
    Check("harness", "validity", ("check_errors",), "no check crashed"),
    Check("interference", "fit", ("interference",), "no two parts in the same space", flag="interference"),
    Check("floating", "fit", ("floating_parts",), "every part touches the assembly"),
    Check("loose_screws", "fastening", ("loose_screws",), "every screw clamps a part"),
    Check("join_claims", "fastening", ("join_claims",), "every fastener JOINS names is in the model"),
    Check("thin_parts", "validity", ("thin_parts",), "no part is a paper-thin skin"),
    Check("motion", "motion", ("motion",), "MOTION poses: collisions, near misses, gears, linkages"),
    Check("joints", "motion", ("joints",), "JOINTS swept over their range"),
    Check("motion_load", "motion", ("motion_load",), "MOTION holds against gravity / springs"),
    Check("joint_torque", "motion", ("joint_torque",), "joint torque against TORQUE_LIMIT"),
    Check("actuators", "motion", ("actuators",), "actuator torque / speed margins"),
    Check("play", "motion", ("play",), "free-play budget per output"),
    Check("require", "function", ("require",), "REQUIRE on OUTPUTS"),
    Check("tendons", "function", ("tendons",), "tendon loops, sheaths, tensions"),
    Check("drive", "function", ("function.drives", "function.error"), "DRIVE torque paths"),
    Check("wheels", "function", ("function.wheels",), "wheels, tyres, traction"),
    Check("ball_joints", "function", ("function.ball_joints",), "ball joints seated"),
    Check("stance", "function", ("stance",), "standing joint torques, CG over the feet"),
    Check("support", "function", ("support",), "CG margin inside the supports"),
    Check("balance", "function", ("balance",), "balance (reaction-wheel or two-wheeled)", flag="balance"),
    Check("rocket", "function", ("rocket",), "stability, thrust, gimbal authority"),
    Check("fastening", "fastening", ("function.attachment",), "every part is held by something"),
    Check("bolts", "fastening", ("bolts",), "bolted joints: tension / shear"),
    Check("screw_access", "fastening", ("screw_access",), "a driver reaches every screw", flag="screw_access",
          full_only=True),
    Check("assembly_seq", "fastening", ("assembly_seq.glue_ups",), "built in small steps, not big glue-ups",
          flag="assembly_seq", full_only=True, default="advisory"),
    Check("assembly_stuck", "fastening", ("assembly_seq.stuck",), "every part can be put in by a straight move",
          flag="assembly_seq", full_only=True),
    Check("structure", "structure", ("structure",), "FEA per load case", flag="structure", full_only=True),
    Check("joint_loads", "structure", ("joint_loads",), "bearing loads against their ratings"),
    Check("electrical", "electrical", ("electrical",), "circuit ratings, budget, wire routes"),
    Check("pcbs", "electrical", ("pcbs",), "own boards: nets, copper, clearances"),
    Check("boards", "electrical", ("boards",), "catalogue boards: ports, mounting, removal"),
    Check("thermal", "electrical", ("thermal",), "heat against the vents"),
    Check("connectors", "electrical", ("connectors",), "plug and cable-bend room"),
    Check("bed_fit", "make", ("bed_fit",), "printed parts fit the bed"),
    Check("cnc", "make", ("cnc",), "machined parts: setups, corners"),
    Check("process", "make", ("process_missing",), "metal parts say how they are made"),
    Check("choices", "function", ("choices_missing",), "system requirements set the actuators / power (CHOICES)"),
    Check("rounding", "make", ("fillet_report",), "fillets came out as asked"),
    Check("feature_audit", "make", ("feature_audit",), "every hole / cut has a job", flag="feature_audit",
          full_only=True),
    Check("stacked_faces", "form", ("stacked_faces",), "no plates a hairline apart", flag="form"),
    Check("pass_through", "form", ("pass_through",), "no bought part poking through a designed one", flag="form"),
    Check("edge_breaks", "form", ("edge_breaks",), "outside edges broken (no raw saw-cut parts)", flag="looks",
          full_only=True, default="advisory"),
    Check("off_library", "form", ("off_library",), "SolidCraft designs use the harness's bought parts"),
    Check("stand_ins", "form", ("stand_ins",), "bought parts modelled, not bare boxes", flag="looks", full_only=True),
    # (blocks: a box hides the real tab holes, cable exit and clearances, so a design on one is not finished)
    Check("skin_breaks", "form", ("skin_breaks",), "nothing inside breaks through a styled shell's skin",
          flag="looks", full_only=True),
    Check("ledges", "form", ("ledges",), "no near-flush steps on the outer skin", flag="looks", full_only=True,
          default="advisory"),
    Check("seams", "form", ("seams",), "no seam lines where a union left one surface split", flag="looks",
          full_only=True, default="advisory"),
    Check("radius_families", "form", ("radius_families",), "one radius family per part, not many unrelated radii",
          flag="looks", full_only=True, default="advisory"),
    Check("near_coaxial", "form", ("near_coaxial",), "holes, bores and pins meant to share an axis share it",
          flag="looks", full_only=True, default="advisory"),
)
# The declaration that switches a check on (checks not listed run on every assembly). A check whose declaration is
# absent did not run: the summary says so (plan.not_declared), so "zero feedback" is read against what was checked.
NEEDS: Dict[str, Tuple[str, ...]] = {
    "spec": ("SPEC",), "motion": ("MOTION",), "joints": ("JOINTS",), "motion_load": ("MOTION", "MASSES"),
    "joint_torque": ("JOINTS", "TORQUE_LIMIT"), "actuators": ("ACTUATORS",), "play": ("PLAY",), "require": ("REQUIRE",),
    "tendons": ("TENDONS",), "drive": ("DRIVE",), "stance": ("STANCE",), "support": ("SUPPORT",),
    "balance": ("BALANCE",), "rocket": ("ROCKET",), "bolts": ("BOLTS",), "structure": ("STRUCTURE",),
    "electrical": ("ELECTRICAL",), "pcbs": ("PCBS",), "connectors": ("CONNECTORS",), "cnc": ("PROCESS",),
}
GROUPED = {"LOADS": ("EXTERNAL_LOADS", "SPRINGS", "FRICTION", "GRAVITY"), "ACTUATORS": ("TORQUE_LIMIT", "ACTUATOR_TORQUE")}
# Of those, the ones a design of each intent is normally expected to answer: shown in the summary when undeclared.
EXPECT: Dict[str, Tuple[str, ...]] = {
    "mechanism": ("motion", "joints", "actuators", "joint_torque", "drive", "structure", "electrical"),
    "mvp": ("motion", "joints", "actuators"),
    "styled": (),
}
BY_ID = {c.id: c for c in REGISTRY}
GROUPS = tuple(dict.fromkeys(c.group for c in REGISTRY))
# result keys that are context for every check, not a check of their own
CONTEXT_KEYS = ("parts", "purchased", "imported", "imported_notes", "process", "deferred_parts")   # (process: how each part is made)

# What each intent turns DOWN from "block" (by group or by check id; a check id wins over its group).
#   mechanism: nothing: it must work, be held together and be makeable.
#   mvp:       function first. Looks and tidiness are notes until it works: doubled plates, rounding, features
#              without a job, driver access. Everything that decides whether it works still blocks.
#   styled:    the surface is the product (a shell, a body, a concept model with no fasteners yet): fastening and
#              shop-floor checks are notes; form checks block, and the surface tools are the next thing to run.
INTENTS: Dict[str, Dict[str, str]] = {
    "mechanism": {},
    "mvp": {"form": "advisory", "rounding": "advisory", "feature_audit": "advisory", "screw_access": "advisory",
            "assembly_stuck": "advisory"},
    "styled": {"fastening": "advisory", "make": "advisory"},
}
# What to run next, per intent, once the blocking list is empty (the tools the checks above do not cover).
NEXT_TOOLS: Dict[str, List[str]] = {
    "mechanism": ["agent_build --full (feature audit, screw access, FEA, full joint sweep)",
                  "the would-it-work pass, part by part (agent_instructions.md, step 6)"],
    "mvp": ["agent_build --full once it works", "then drop INTENT (or set \"mechanism\") and clear the advisory list"],
    "styled": ["python -m cad_bench.surface_quality (creases of 1-20 deg)",
               "agent_build --look --ref=photo.png against the reference",
               "python -m cad_bench.reference.match compare, when there is a reference STEP"],
}


@dataclass
class Plan:
    intent: Tuple[str, ...] = ("mechanism",)
    levels: Dict[str, str] = field(default_factory=dict)        # check id -> level
    reasons: Dict[str, str] = field(default_factory=dict)       # check id -> why it is not "block"
    problems: List[str] = field(default_factory=list)           # a bad INTENT / CHECKS declaration (blocks)

    @property
    def off(self) -> List[str]:
        return [c for c, v in self.levels.items() if v == "off"]

    def job_flags(self) -> Dict[str, bool]:
        """Runner switches: a piece of work is skipped only when EVERY check behind its flag is off."""
        flags: Dict[str, List[bool]] = {}
        for c in REGISTRY:
            if c.flag:
                flags.setdefault(c.flag, []).append(self.levels.get(c.id, "block") == "off")
        return {f: False for f, offs in flags.items() if all(offs)}

    def not_declared(self, code: str) -> Dict[str, List[str]]:
        """{check id: [missing declarations]}: checks that did not run because the program does not declare what
        they read (read from the program text: a top-level ``NAME =`` / ``NAME: type =``)."""
        import re
        have = set(re.findall(r"^([A-Z][A-Z0-9_]*)\s*(?::[^=\n]+)?=(?!=)", code, re.M))
        for group, names in GROUPED.items():               # (the grouped forms fill the older names: occ_runner.normalize_decls)
            if group in have:
                have |= set(names)
        return {c: [d for d in decl if d not in have] for c, decl in NEEDS.items()
                if self.levels.get(c) != "off" and any(d not in have for d in decl)}

    def unchecked(self, code: str) -> Dict[str, str]:
        """The undeclared checks this intent normally answers: {check: "declare X (what it checks)"}."""
        want = {c for i in self.intent for c in EXPECT.get(i, ())}
        return {c: f"declare {' + '.join(d)}: {BY_ID[c].what}" for c, d in self.not_declared(code).items() if c in want}

    def next_tools(self) -> List[str]:
        return [t for i in self.intent for t in NEXT_TOOLS.get(i, [])]

    def describe(self) -> Dict[str, Any]:
        d: Dict[str, Any] = {"intent": list(self.intent)}
        for lv in ("advisory", "off"):
            ids = [c for c, v in self.levels.items() if v == lv]
            if ids:
                d[lv] = {c: self.reasons.get(c, "") for c in ids}
        return d


def _literal(code: str, name: str) -> Any:
    """The value of a top-level ``NAME = <literal>`` (None when absent; raises ValueError when not a literal)."""
    try:
        tree = ast.parse(code)
    except SyntaxError:
        return None                                              # the build reports the syntax error itself
    val = None
    for node in tree.body:
        if isinstance(node, ast.Assign) and any(isinstance(t, ast.Name) and t.id == name for t in node.targets):
            try:
                val = ast.literal_eval(node.value)
            except Exception:
                raise ValueError(f"{name} must be a plain literal (the harness reads it before the program runs)")
    return val


def plan_for(code: str) -> Plan:
    """The plan a program declares: INTENT (str or tuple of str), CHECKS ({check or group: "level: reason"})."""
    p = Plan()
    try:
        intent, over = _literal(code, "INTENT"), _literal(code, "CHECKS")
    except ValueError as e:
        p.problems.append(f"Check plan: {e}.")
        intent, over = None, None
    names = (intent,) if isinstance(intent, str) else tuple(intent or ())
    bad = [n for n in names if n not in INTENTS]
    if bad or (intent is not None and not names):
        p.problems.append(f"Check plan: INTENT {intent!r} is not one of {sorted(INTENTS)} (or a tuple of them).")
        names = tuple(n for n in names if n in INTENTS)
    p.intent = names or ("mechanism",)
    p.levels = {c.id: "block" for c in REGISTRY}
    # several intents: a check is turned down only if EVERY stated intent turns it down (a styled mechanism must
    # still be fastened), and then to the strictest of their levels
    for c in REGISTRY:
        lv = []
        for i in p.intent:
            t = INTENTS[i]
            lv.append(t.get(c.id, t.get(c.group, "block")))
        level = min(lv, key=LEVELS.index)
        if LEVELS.index(c.default) > LEVELS.index(level):
            level = c.default
            p.levels[c.id] = level
            p.reasons[c.id] = "advisory by default" + (" (a looks measure)" if c.group == "form" else "")
        elif level != "block" and c.group not in LOCKED_GROUPS:
            p.levels[c.id] = level
            p.reasons[c.id] = "INTENT " + " + ".join(p.intent)
    for key, val in (over.items() if isinstance(over, dict) else []):
        level, _, why = str(val).partition(":")
        level, why = level.strip().lower(), why.strip()
        ids = [c.id for c in REGISTRY if key in (c.id, c.group)]
        if not ids or level not in LEVELS:
            p.problems.append(f"Check plan: CHECKS[{key!r}] = {val!r}: the key must be a check or group "
                              f"({', '.join(GROUPS)}; ids in occ_services/check_plan.py) and the value "
                              f"'block | advisory | off: reason'.")
            continue
        if level != "block" and not why:
            p.problems.append(f"Check plan: CHECKS[{key!r}] turns a check down without a reason: write "
                              f"'{level}: why it does not apply to this design'.")
            continue
        for i in ids:
            if BY_ID[i].group in LOCKED_GROUPS and level != "block":
                p.problems.append(f"Check plan: {i!r} ({BY_ID[i].what}) cannot be turned down for any design.")
                continue
            p.levels[i] = level
            if level == "block":
                p.reasons.pop(i, None)
            else:
                p.reasons[i] = why
    if over is not None and not isinstance(over, dict):
        p.problems.append("Check plan: CHECKS must be a dict {check or group: 'level: reason'}.")
    return p


def _without(res: Dict[str, Any], keys) -> Dict[str, Any]:
    out = copy.copy(res)
    for k in keys:
        top, _, sub = k.partition(".")
        if not sub:
            out.pop(top, None)
        elif isinstance(out.get(top), dict):
            out[top] = {a: b for a, b in out[top].items() if a != sub}
    return out


def attribute(res: Dict[str, Any], check_feedback: Callable[[Dict[str, Any]], List[str]]) -> List[Tuple[str, str]]:
    """Every feedback item with the check that raised it: [(check id, text)], in check_feedback's order.

    check_feedback stays one function of the result; an item belongs to the check whose result keys, when taken away,
    make it disappear (the last such check in REGISTRY order: a joint sweep's message also quotes the mesh check's
    keys, and it is still the joint sweep's; "other" if none: a key no row owns)."""
    full = check_feedback(copy.deepcopy(res))
    owner: Dict[int, str] = {}
    for c in REGISTRY:
        if not any(k.partition(".")[0] in res for k in c.keys):
            continue
        rest = check_feedback(copy.deepcopy(_without(res, c.keys)))
        left = list(rest)
        for i, item in enumerate(full):
            if item in left:
                left.remove(item)
            else:
                owner[i] = c.id                                  # the last (most specific) owner wins
    return [(owner.get(i, "other"), item) for i, item in enumerate(full)]


GROUP_MIN = 3                    # this many items of one check in one template become one line


def _template(text: str) -> str:
    import re
    return re.sub(r"'[^']*'|\[[^\]]*\]|\([^)]*\)|-?\d+(\.\d+)?", "#", text)


def group(items: List[Tuple[str, str]]) -> List[Tuple[str, str, int]]:
    """Collapse items of one check that say the same thing about different parts (17 "'x' is not fastened" lines on
    an early arm, each ~300 characters of the same advice) into one: the first in full, then the first sentence of
    each of the others. Returns [(check, text, how many items it stands for)], in the original order."""
    import re
    buckets: Dict[Tuple[str, str], List[int]] = {}
    for i, (cid, text) in enumerate(items):
        buckets.setdefault((cid, _template(text)), []).append(i)
    out, done = [], set()
    for i, (cid, text) in enumerate(items):
        if i in done:
            continue
        idx = buckets[(cid, _template(text))]
        if len(idx) < GROUP_MIN:
            out.append((cid, text, 1))
            continue
        done.update(idx)
        prefix = re.match(r"^[A-Z][A-Za-z ]*: ", text)
        heads = []
        for k in idx[1:]:
            h = re.split(r"(?<=[^.])\.\s", items[k][1], maxsplit=1)[0].rstrip(".")
            heads.append(h[len(prefix.group(0)):] if prefix and h.startswith(prefix.group(0)) else h)
        out.append((cid, f"[{len(idx)} alike] {text} The same for: " + "; ".join(heads) + ".", len(idx)))
    return out


def split(res: Dict[str, Any], plan: Plan, check_feedback: Callable[[Dict[str, Any]], List[str]]) -> Dict[str, Any]:
    """{"feedback": blocking items, "advisory": [...], "by_check": {id: {"level", "n"}}} for a built result.
    A check_feedback that takes ``looks`` is asked for the looks measures too (studio.check_feedback leaves them out
    unless asked, so the app's repair loops never spend a turn on an advisory item)."""
    try:
        import inspect
        if "looks" in inspect.signature(check_feedback).parameters:
            _cf = check_feedback
            check_feedback = lambda r: _cf(r, looks=True)        # noqa: E731
    except (TypeError, ValueError):
        pass
    items = attribute(res, check_feedback)
    out: Dict[str, Any] = {"feedback": list(plan.problems), "advisory": [], "by_check": {}}
    for cid, text, n in group(items):
        level = plan.levels.get(cid, "block")
        if level == "off":
            continue
        out["feedback" if level == "block" else "advisory"].append(text)
        e = out["by_check"].setdefault(cid, {"level": level, "n": 0})
        e["n"] += n                                  # by_check counts the items, not the lines
    return out
