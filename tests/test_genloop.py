"""The LLM side of the generation loop (occ_services/genloop.py): edit blocks, caching kwargs, the trace, and the
studio loop's use of them (no API key, no CAD build)."""
import asyncio
import json
from types import SimpleNamespace

from occ_services import genloop, studio

CODE = """from build123d import *
L = 40  # plate length
W = 20
result = Box(L, W, 5)
SPEC = {"size": [L, W, 5]}
"""


def test_edit_blocks_apply_exact_and_whitespace_tolerant():
    reply = ("Made the plate longer.\n<<<<<<< SEARCH\nL = 40  # plate length\n=======\nL = 50  # plate length\n"
             ">>>>>>> REPLACE\n\n```\n<<<<<<< SEARCH\nW = 20   \n=======\nW = 25\n>>>>>>> REPLACE\n```\n")
    new, errs = genloop.apply_edit_blocks(CODE, reply)
    assert errs == [] and "L = 50" in new and "W = 25" in new and new.count("result = Box") == 1
    assert genloop.summary_line(reply) == "Made the plate longer."


def test_edit_blocks_all_or_nothing():
    reply = ("<<<<<<< SEARCH\nL = 40  # plate length\n=======\nL = 50\n>>>>>>> REPLACE\n"
             "<<<<<<< SEARCH\nH = 99\n=======\nH = 1\n>>>>>>> REPLACE\n")
    new, errs = genloop.apply_edit_blocks(CODE, reply)
    assert new is None and len(errs) == 1 and "not found" in errs[0]
    dup = "<<<<<<< SEARCH\nW = 20\n=======\nW = 21\n>>>>>>> REPLACE\n"
    assert "occurs 2 times" in genloop.apply_edit_blocks(CODE + "W = 20\n", dup)[1][0]


def test_code_from_reply_prefers_blocks_else_full_program():
    full = "Rewrote it.\n```python\n" + CODE.replace("40", "45") + "```"
    code, errs = genloop.code_from_reply(full, CODE, studio.extract_code)
    assert "L = 45" in code and not errs


def test_request_kwargs_cache_system_and_tail(monkeypatch):
    monkeypatch.setattr(genloop, "PROMPT_CACHE", True)
    kw = genloop.request_kwargs("m", "SYS", [{"role": "user", "content": "hi"}], 100)
    assert kw["system"][0]["cache_control"] == {"type": "ephemeral"} and kw["system"][0]["text"] == "SYS"
    assert kw["extra_body"]["cache_control"] == {"type": "ephemeral"}
    assert kw["messages"][0]["content"] == "hi"                   # messages are never rewritten
    one_shot = genloop.request_kwargs("m", "SYS", [], 100, cache_tail=False)
    assert "extra_body" not in one_shot
    monkeypatch.setattr(genloop, "PROMPT_CACHE", False)
    assert genloop.request_kwargs("m", "SYS", [], 100)["system"] == "SYS"


def test_ask_records_usage_and_purpose():
    class Msgs:
        async def create(self, **kw):
            u = SimpleNamespace(input_tokens=10, output_tokens=5, cache_read_input_tokens=1000, cache_creation_input_tokens=0)
            return SimpleNamespace(content=[SimpleNamespace(type="text", text="ok")], usage=u, stop_reason="end_turn")

    async def run():
        tr = genloop.trace_begin()
        with genloop.llm_call("critique", cache_tail=False):
            out = await genloop.ask(SimpleNamespace(messages=Msgs()), "S", [], 10, "model-x")
        return out, tr
    out, tr = asyncio.run(run())
    ev = tr["events"][0]
    assert out == "ok" and ev["purpose"] == "critique" and ev["cache_read_input_tokens"] == 1000 and ev["model"] == "model-x"
    assert genloop.summarize(tr)["llm"]["output_tokens"] == 5


def test_latency_model_reads_cache_on_the_next_turn():
    c = genloop.LatencyModelClient(["a", "b"], ttft_s=0, scale=0.0)
    kw1 = genloop.request_kwargs("m", "S" * 4000, [{"role": "user", "content": "x" * 4000}], 10)
    kw2 = genloop.request_kwargs("m", "S" * 4000, [{"role": "user", "content": "x" * 4000},
                                                    {"role": "assistant", "content": "a"},
                                                    {"role": "user", "content": "fix"}], 10)

    async def run():
        r1 = await c.messages.create(**kw1)
        r2 = await c.messages.create(**kw2)
        return r1, r2
    r1, r2 = asyncio.run(run())
    assert r1.usage.cache_read_input_tokens == 0 and r2.usage.cache_read_input_tokens > 2000


def _events(chunks):
    return [json.loads(c[len("data: "):]) for c in chunks if c.startswith("data: ")]


def test_edit_stream_applies_blocks_and_falls_back(monkeypatch, tmp_path):
    """An edit reply with blocks is applied without a full program; one whose blocks miss gets one full-program turn."""
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    monkeypatch.setattr(studio, "EDIT_BLOCKS", True)
    calls = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        calls.append(messages[-1]["content"])
        if len(calls) == 1:
            return "Longer.\n<<<<<<< SEARCH\nL = 99\n=======\nL = 50\n>>>>>>> REPLACE\n"      # does not apply
        return "Here.\n```python\n" + CODE.replace("L = 40", "L = 50") + "```"

    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-blocks", CODE, prompt="plate"))

    async def run():
        return [c async for c in studio.edit_stream("job-blocks", "make it 50 long")]
    evs = _events(asyncio.run(run()))
    assert evs[-1]["type"] == "result", evs
    assert "SEARCH/REPLACE" in calls[0] and "did not apply" in calls[1]
    final = evs[-1]
    assert "L = 50" in final["code"] and "timings" in final and abs(final["measure"]["size"][0] - 50) < 1e-6
    kinds = [e["type"] for e in evs]
    assert "preview" in kinds and final["versions"][-1]["label"].startswith("edit:") and final["prompt"] == "plate"
    renders = [e for e in final["timings"]["events"] if e["kind"] == "render"]
    assert len(renders) == 1                                    # one render, after the loop


def test_failed_edit_restores_the_files_without_a_rebuild(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    monkeypatch.setattr(studio, "MAX_BUILD_REPAIRS", 0)

    async def fake_ask(client, system, messages, max_tokens=16000):
        return "Broke it.\n```python\nraise ValueError('nope')\n```"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    before = asyncio.run(studio.rebuild("job-fail", CODE, prompt="plate"))
    d = studio.job_dir("job-fail")
    glb = (d / "model.glb").read_bytes()

    async def run():
        return [c async for c in studio.edit_stream("job-fail", "break it")]
    evs = _events(asyncio.run(run()))
    assert evs[-1]["type"] == "error"
    assert (d / "model.py").read_text() == CODE and (d / "model.glb").read_bytes() == glb
    assert json.loads((d / "result.json").read_text())["versions"] == before["versions"]


def test_edit_blocks_ignore_section_rules_in_code():
    code = "A = 1\n# =========\nB = 2\n"
    reply = "<<<<<<< SEARCH\nA = 1\n# =========\n=======\nA = 3\n# =========\n>>>>>>> REPLACE\n"
    new, errs = genloop.apply_edit_blocks(code, reply)
    assert not errs and new == "A = 3\n# =========\nB = 2\n"
    insert = "<<<<<<< SEARCH\nB = 2\n=======\nB = 2\nC = 4\n>>>>>>> REPLACE"
    assert genloop.apply_edit_blocks(code, insert)[0].endswith("B = 2\nC = 4\n")


ASM = '''from build123d import *
L = 40
def make_base(l):
    return Box(l, 20, 5, align=(Align.CENTER, Align.CENTER, Align.MIN))
base = make_base(L)
post = Pos(0, 0, 5) * Cylinder(4, 20, align=(Align.CENTER, Align.CENTER, Align.MIN))
parts = {"base": base, "post": post}
result = Compound(list(parts.values()))
SPEC = {"size": [L, 20, 25]}
'''


def test_part_code_hints_point_at_the_lines():
    hints = studio.part_code_hints(ASM, ["post", "base", "nope"])
    assert len(hints) == 2 and "`post` (lines 6-6)" in hints[0] and "`base` (lines 5-5)" in hints[1]


def test_new_findings_ignore_numbers():
    before = ["Parts 'a' and 'b' intersect (3.2 volume units, 1.0% of the smaller part)."]
    after = ["Parts 'a' and 'b' intersect (4.1 volume units, 1.3% of the smaller part).", "Floating parts: 'c'."]
    assert studio.new_findings(before, after) == ["Floating parts: 'c'."]


def test_annotation_text_from_marks_and_pins():
    b = {"text": "make the post thicker", "marks": [{"kind": "circle", "parts": [{"name": "post", "share": 0.8}],
                                                    "center3d": [0, 0, 15]}],
         "pins": [{"part": "post", "point": [4, 0, 20], "normal": [1, 0, 0]}]}
    t = studio.annotation_text(b)
    assert "make the post thicker" in t and "'post' (80 %)" in t and "(4, 0, 20)" in t
    assert studio.annotation_text({"instruction": "X"}) == "X"


def test_annotate_stream_edits_previews_and_records(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    seen = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        seen.append(messages)
        return ("Post radius 4 -> 6.\n<<<<<<< SEARCH\npost = Pos(0, 0, 5) * Cylinder(4, 20,\n=======\n"
                "post = Pos(0, 0, 5) * Cylinder(6, 20,\n>>>>>>> REPLACE\n")

    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-ann", ASM, prompt="plate with post"))
    bundle = {"text": "make the post thicker", "marks": [{"kind": "circle", "parts": [{"name": "post", "share": 1.0}]}]}

    async def run():
        return [c async for c in studio.annotate_stream("job-ann", bundle)]
    evs = _events(asyncio.run(run()))
    kinds = [e["type"] for e in evs]
    assert kinds[-1] == "result", evs[-1]
    assert kinds.index("preview") < kinds.index("result") and len(seen) == 1     # one turn, no repair
    first = seen[0][0]["content"]
    assert first[0]["cache_control"] == {"type": "ephemeral"} and "CURRENT CODE" in first[0]["text"]
    assert "Part 'post' is" in first[-1]["text"] and "SEARCH/REPLACE" in first[-1]["text"]
    final = evs[-1]
    assert "Cylinder(6, 20" in final["code"] and final["edit_mode"] == "blocks"
    assert final["versions"][-1]["label"].startswith("annotation") and final["edits"][-1]["summary"] == "Post radius 4 -> 6."
    assert any(e["kind"] == "build" for e in final["timings"]["events"])


def test_generate_streams_the_spec_before_the_code_finishes(monkeypatch, tmp_path):
    """With a streaming client, the spec event goes out when the code fence opens, while the model still writes."""
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    reply = "DESIGN SPEC\n- Assumptions: plate 40 x 20 x 5\n\n```python\n" + CODE + "```"
    order = []

    class S:
        def __init__(self, kw):
            self.kw = kw

        async def __aenter__(self):
            return self

        async def __aexit__(self, *a):
            return False

        def __aiter__(self):
            async def gen():
                for chunk in (reply[:40], reply[40:60], reply[60:]):
                    yield SimpleNamespace(type="content_block_delta", delta=SimpleNamespace(type="text_delta", text=chunk))
                    await asyncio.sleep(0.05)
                order.append("stream-end")
            return gen()

        async def get_final_message(self):
            sysb = self.kw["system"][0]["text"] if isinstance(self.kw["system"], list) else self.kw["system"]
            text = '{"pass": true, "issues": []}' if "reviewer" in sysb else reply
            return SimpleNamespace(content=[SimpleNamespace(type="text", text=text)], usage=None, stop_reason="end_turn")

    client = SimpleNamespace(messages=SimpleNamespace(stream=lambda **kw: S(kw)))
    monkeypatch.setattr(studio, "_client", lambda: client)

    async def run():
        out = []
        async for c in studio.generate_stream("a 40x20x5 plate", critique=False):
            e = json.loads(c[6:])
            if e["type"] == "spec":
                order.append("spec-partial" if e.get("partial") else "spec")
            out.append(e)
        return out
    evs = asyncio.run(run())
    assert evs[-1]["type"] == "result", evs[-1]
    assert order.index("spec-partial") < order.index("stream-end") < order.index("spec")


def test_grouped_review_sends_findings_and_review_in_one_repair(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    monkeypatch.setattr(studio, "GROUPED_REVIEW", True)
    bad = CODE.replace('SPEC = {"size": [L, W, 5]}', 'SPEC = {"size": [L, W, 9]}')      # a SPEC mismatch finding
    asks = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        asks.append((system, messages[-1]["content"]))
        if "reviewer" in system:
            return '{"pass": false, "issues": ["round the plate corners R3"]}' if len(asks) == 2 else '{"pass": true}'
        return "DESIGN SPEC\n```python\n" + (bad if len(asks) == 1 else CODE) + "```"

    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    monkeypatch.setattr(studio, "_polish_sheets", lambda job_id, limit=6: [])

    async def run():
        return [c async for c in studio.generate_stream("a 40x20x5 plate", critique=True)]
    evs = _events(asyncio.run(run()))
    assert evs[-1]["type"] == "result", evs[-1]
    repair = asks[2][1]
    assert "SPEC mismatch" in repair and "round the plate corners R3" in repair
    assert len(asks) == 4                                     # generate, review, one combined repair, final review


def test_parallel_variants_plan_then_one_turn_each(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    monkeypatch.setattr(studio, "PARALLEL_VARIANTS", True)
    asks = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        t = messages[-1]["content"][0]["text"]
        asks.append(t)
        if "PLANNING STEP" in t:
            return json.dumps({"interpretations": [{"title": "40 long", "reading": "L=40"}, {"title": "50 long", "reading": "L=50"}]})
        L = 50 if "50 long" in t else 40
        return "SPEC\n```python\n" + CODE.replace("L = 40", f"L = {L}") + "```"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)

    async def run():
        return [c async for c in studio.variants_stream("a plate", n=3)]
    evs = _events(asyncio.run(run()))
    v = evs[-1]
    assert v["type"] == "variants" and sorted(x["title"] for x in v["variants"]) == ["40 long", "50 long"]
    assert len(asks) == 3 and sum("Implement this reading" in a for a in asks) == 2


def test_prewarm_writes_the_same_prefix_the_annotation_turn_reads(monkeypatch):
    sent = []

    class M:
        async def create(self, **kw):
            sent.append(kw)
            return SimpleNamespace(content=[], usage=SimpleNamespace(cache_creation_input_tokens=9, cache_read_input_tokens=0),
                                   stop_reason="max_tokens")

        stream = None
    client = SimpleNamespace(messages=M())
    out = asyncio.run(studio.prewarm_annotation(CODE, client=client))
    assert out["cache_creation_input_tokens"] == 9 and sent[0]["max_tokens"] == 0

    async def fake_ask(client_, system, messages, max_tokens=16000):
        sent.append(messages)
        return "x\n```python\n" + CODE + "```"
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.edit_from_annotation(CODE, {"text": "t"}, client=client))
    assert sent[0]["messages"][0]["content"][0] == sent[1][0]["content"][0]       # the cached block, byte for byte


def test_fast_mode_opt_in_and_fallback_on_429(monkeypatch):
    sent = []

    class E(Exception):
        status_code = 429

    class Msgs:
        async def create(self, **kw):
            sent.append(kw)
            if (kw.get("extra_body") or {}).get("speed") == "fast" and len(sent) == 1:
                raise E("fast capacity")
            return SimpleNamespace(content=[SimpleNamespace(type="text", text="ok")], usage=None, stop_reason="end_turn")
    client = SimpleNamespace(messages=Msgs())

    async def run(model):
        tr = genloop.trace_begin()
        with genloop.llm_call("annotate"):
            await genloop.ask(client, "S", [{"role": "user", "content": "x"}], 10, model)
        return tr
    monkeypatch.setenv("STUDIO_SPEED", "fast")
    monkeypatch.setenv("STUDIO_SPEED_FOR", "annotate,edit")
    tr = asyncio.run(run("claude-opus-5-5"))
    assert sent[0]["extra_body"]["speed"] == "fast" and "speed" not in sent[1].get("extra_body", {})
    assert tr["events"][0]["speed"] == "standard"                  # it fell back
    sent.clear()
    asyncio.run(run("claude-haiku-5-5"))                            # not a fast-mode model: never sent
    assert "speed" not in sent[0].get("extra_body", {})
    monkeypatch.setenv("STUDIO_SPEED_FOR", "generate")
    sent.clear()
    asyncio.run(run("claude-opus-5-5"))
    assert "speed" not in sent[0].get("extra_body", {})


def test_annotate_scope_guard_restores_unmarked_parts(monkeypatch, tmp_path):
    """The edit also stretched the unmarked base: one guard turn asks to restore it; the restored edit is kept."""
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    asks = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        asks.append(messages[-1]["content"])
        if len(asks) == 1:                       # thicker post, and (not asked) a longer base
            return ("Post R6.\n<<<<<<< SEARCH\nL = 40\n=======\nL = 50\n>>>>>>> REPLACE\n"
                    "<<<<<<< SEARCH\npost = Pos(0, 0, 5) * Cylinder(4, 20,\n=======\npost = Pos(0, 0, 5) * Cylinder(6, 20,\n"
                    ">>>>>>> REPLACE\n")
        return "Restored the base.\n<<<<<<< SEARCH\nL = 50\n=======\nL = 40\n>>>>>>> REPLACE\n"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-scope", ASM, prompt="plate with post"))
    bundle = {"text": "thicker post", "marks": [{"kind": "circle", "parts": [{"name": "post", "share": 1.0}]}]}

    async def run():
        return [c async for c in studio.annotate_stream("job-scope", bundle)]
    evs = _events(asyncio.run(run()))
    final = evs[-1]
    assert final["type"] == "result", final
    assert len(asks) == 2 and "did not mark" in asks[1] and "'base'" in asks[1]
    assert "L = 40" in final["code"] and "Cylinder(6, 20" in final["code"]
    assert set(final["edit_scope"]["changed"]) == {"post"} and final["edit_scope"]["marked"] == ["post"]
    assert final["edit_summary"] == "Post R6." and final["edit_mode"] == "blocks"      # the edit's, not the guard turn's


def test_changed_parts_kinds():
    a = {"p": {"bbox": [10, 10, 10], "faces": 6, "g": 1.0, "cg": [0, 0, 5]}, "q": {"bbox": [1, 1, 1], "faces": 6, "g": 1, "cg": [0, 0, 0]}}
    b = {"p": {"bbox": [10, 10, 10], "faces": 6, "g": 1.0, "cg": [0, 2, 5]}, "r": {"bbox": [1, 1, 1], "faces": 6, "g": 1, "cg": [0, 0, 0]}}
    c = studio.changed_parts(a, b)
    assert c["p"].startswith("moved") and c["q"] == "removed" and c["r"] == "added"


def test_rejected_automatic_caching_falls_back_once(monkeypatch):
    sent = []

    class E(Exception):
        status_code = 400

    class Msgs:
        async def create(self, **kw):
            sent.append(kw)
            if "extra_body" in kw:
                raise E("cache_control: Extra inputs are not permitted")
            return SimpleNamespace(content=[SimpleNamespace(type="text", text="ok")], usage=None, stop_reason="end_turn")
    monkeypatch.setattr(genloop, "PROMPT_CACHE", True)
    monkeypatch.setattr(genloop, "_AUTO_CACHE_OK", [True])
    c = SimpleNamespace(messages=Msgs())
    assert asyncio.run(genloop.ask(c, "S", [{"role": "user", "content": "x"}], 10, "m")) == "ok"
    assert asyncio.run(genloop.ask(c, "S", [{"role": "user", "content": "x"}], 10, "m")) == "ok"
    assert len(sent) == 3 and "extra_body" not in sent[2]          # the second call no longer sends it
    assert sent[2]["system"][0]["cache_control"] == {"type": "ephemeral"}      # the system block stays cached


def test_scope_feedback_with_bbox_and_cg_only():
    """The viewer passes {part: {"bbox", "cg"}} (no faces / mass)."""
    before = {"post": {"bbox": [8, 8, 20], "cg": [0, 0, 15]}, "base": {"bbox": [40, 20, 5], "cg": [0, 0, 2.5]}}
    same = {"post": {"bbox": [12, 12, 20], "cg": [0, 0, 15]}, "base": {"bbox": [40, 20, 5], "cg": [0, 0, 2.5]}}
    moved = {"post": {"bbox": [12, 12, 20], "cg": [0, 0, 15]}, "base": {"bbox": [40, 20, 5], "cg": [3, 0, 2.5]}}
    b = {"text": "thicker post", "selected": ["post"]}
    assert studio.scope_feedback(b, before, same) is None
    msg = studio.scope_feedback(b, before, moved)
    assert msg and "'base': moved" in msg


def test_prewarm_uses_the_annotation_speed(monkeypatch):
    sent = []

    class M:
        stream = None

        async def create(self, **kw):
            sent.append(kw)
            return SimpleNamespace(content=[], usage=None, stop_reason="max_tokens")
    monkeypatch.setenv("STUDIO_SPEED", "fast")
    monkeypatch.setenv("STUDIO_SPEED_FOR", "annotate")
    monkeypatch.setattr(studio, "_model", lambda: "claude-opus-5-5")
    asyncio.run(studio.prewarm_annotation(CODE, client=SimpleNamespace(messages=M())))
    assert sent[0]["extra_body"]["speed"] == "fast"


def test_cost_estimate():
    e = {"kind": "llm", "s": 1, "model": "claude-opus-5-5", "input_tokens": 1000, "output_tokens": 1000,
         "cache_read_input_tokens": 10000, "cache_creation_input_tokens": 0, "speed": "standard"}
    assert abs(genloop.call_cost(e) - (4000 + 20000 + 10000 * 0.2) / 1e6) < 1e-9
    assert abs(genloop.call_cost({**e, "speed": "fast"}) - 2 * genloop.call_cost(e)) < 1e-12
    assert genloop.call_cost({**e, "model": "nope"}) is None
    assert genloop.summarize({"t0": 0, "events": [e]})["llm"]["cost_usd"] == round(genloop.call_cost(e), 4)


def test_edit_streams_the_geometry_before_the_checks(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)

    async def fake_ask(client, system, messages, max_tokens=16000):
        return "Longer.\n<<<<<<< SEARCH\nL = 40\n=======\nL = 50\n>>>>>>> REPLACE\n"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-geo", ASM, prompt="plate with post"))

    async def run():
        return [c async for c in studio.edit_stream("job-geo", "make it 50 long")]
    evs = _events(asyncio.run(run()))
    kinds = [e["type"] for e in evs]
    assert evs[-1]["type"] == "result", evs[-1]
    assert kinds.index("geometry") < kinds.index("preview")
    geo = evs[kinds.index("geometry")]
    assert {q["name"] for q in geo["parts"]} == {"base", "post"} and geo["parts"][0]["glb"].startswith("/studio/artifact/")


def test_part_edit_gets_code_hints_and_the_scope_guard(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    asks = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        c = messages[-1]["content"]
        asks.append(c if isinstance(c, str) else c[0]["text"])
        if len(asks) == 1:
            return ("Post R6.\n<<<<<<< SEARCH\nL = 40\n=======\nL = 50\n>>>>>>> REPLACE\n"
                    "<<<<<<< SEARCH\npost = Pos(0, 0, 5) * Cylinder(4, 20,\n=======\npost = Pos(0, 0, 5) * Cylinder(6, 20,\n"
                    ">>>>>>> REPLACE\n")
        return "Restored.\n<<<<<<< SEARCH\nL = 50\n=======\nL = 40\n>>>>>>> REPLACE\n"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-part", ASM, prompt="plate with post"))

    async def run():
        return [c async for c in studio.edit_stream("job-part", "thicker", part="post")]
    evs = _events(asyncio.run(run()))
    assert evs[-1]["type"] == "result", evs[-1]
    assert "Part 'post' is" in asks[0] and len(asks) == 2 and "'base'" in asks[1]
    assert "L = 40" in evs[-1]["code"] and "Cylinder(6, 20" in evs[-1]["code"]


def test_search_matches_whole_lines_only():
    code = "BOSS_R = 5\nR = 5\nW = 50\n"
    new, errs = genloop.apply_edit_blocks(code, "<<<<<<< SEARCH\nR = 5\n=======\nR = 6\n>>>>>>> REPLACE\n")
    assert not errs and new == "BOSS_R = 5\nR = 6\nW = 50\n"
    new, errs = genloop.apply_edit_blocks(code, "<<<<<<< SEARCH\nW = 5\n=======\nW = 7\n>>>>>>> REPLACE\n")
    assert new is None and "not found" in errs[0]                   # never 'W = 70'


def test_new_findings_keep_digits_in_names():
    before = ["'link_1' collides with 'base' (2.5 mm3)."]
    assert studio.new_findings(before, ["'link_2' collides with 'base' (3.1 mm3)."]) == ["'link_2' collides with 'base' (3.1 mm3)."]
    assert studio.new_findings(before, ["'link_1' collides with 'base' (9.0 mm3)."]) == []


def test_an_error_mid_edit_restores_the_job(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    calls = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        calls.append(1)
        if len(calls) == 1:
            return "Broke it.\n```python\nraise ValueError('nope')\n```"
        raise RuntimeError("API down")                          # the repair turn fails
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    before = asyncio.run(studio.rebuild("job-err", CODE, prompt="plate"))
    d = studio.job_dir("job-err")

    async def run():
        return [c async for c in studio.edit_stream("job-err", "x")]
    try:
        asyncio.run(run())
    except RuntimeError:
        pass
    assert (d / "model.py").read_text() == CODE
    assert json.loads((d / "result.json").read_text())["versions"] == before["versions"]


def test_a_broken_scope_fix_keeps_the_clean_build(monkeypatch, tmp_path):
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)
    monkeypatch.setattr(studio, "MAX_BUILD_REPAIRS", 1)
    asks = []

    async def fake_ask(client, system, messages, max_tokens=16000):
        asks.append(1)
        if len(asks) == 1:                                       # thicker post + an unasked longer base
            return ("Post R6.\n<<<<<<< SEARCH\nL = 40\n=======\nL = 50\n>>>>>>> REPLACE\n"
                    "<<<<<<< SEARCH\npost = Pos(0, 0, 5) * Cylinder(4, 20,\n=======\npost = Pos(0, 0, 5) * Cylinder(6, 20,\n"
                    ">>>>>>> REPLACE\n")
        return "Restored.\n<<<<<<< SEARCH\nL = 50\n=======\nL = undefined_name\n>>>>>>> REPLACE\n"   # breaks the build
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-good", ASM, prompt="plate with post"))
    bundle = {"text": "thicker post", "selected": ["post"]}

    async def run():
        return [c async for c in studio.annotate_stream("job-good", bundle)]
    evs = _events(asyncio.run(run()))
    final = evs[-1]
    assert final["type"] == "result", final
    assert "L = 50" in final["code"] and "Cylinder(6, 20" in final["code"]          # the clean build before the fix
    assert (studio.job_dir("job-good") / "model.py").read_text() == final["code"]


def test_disconnect_during_a_build_restores_after_the_build(monkeypatch, tmp_path):
    """The page goes away right after the geometry event: the build finishes, then the previous files come back."""
    monkeypatch.setattr(studio, "STUDIO_ROOT", tmp_path)

    async def fake_ask(client, system, messages, max_tokens=16000):
        return "Longer.\n<<<<<<< SEARCH\nL = 40\n=======\nL = 50\n>>>>>>> REPLACE\n"
    monkeypatch.setattr(studio, "_client", lambda: object())
    monkeypatch.setattr(studio, "_ask", fake_ask)
    asyncio.run(studio.rebuild("job-dc", ASM, prompt="plate with post"))
    d = studio.job_dir("job-dc")

    async def run():
        gen = studio.edit_stream("job-dc", "make it 50 long")
        async for c in gen:
            if '"type": "geometry"' in c:
                break                                          # the client disconnects here
        await gen.aclose()
        t = studio._BUILDING.get("job-dc")
        if t is not None:
            await asyncio.wait({t})
        await asyncio.sleep(0.1)
    asyncio.run(run())
    assert (d / "model.py").read_text() == ASM and "job-dc" not in studio._BUILDING

