"""
The LLM side of Studio's generation loop, kept apart from studio.py so the loop can be timed, cached and sped up
without touching the build / check code:

* ``trace_begin`` / ``span`` / ``current_trace``: a per-job timeline (every model call with its latency, time to
  first token and token counts incl. cache reads/writes; every build, render and critique). studio writes it to the
  job's result as ``timings`` and ``cad_bench/genloop_bench.py`` summarises it.
* ``ask``: one model turn, streamed, with prompt caching on (the 11 k-token system prompt and the growing
  repair conversation are read from the cache instead of re-processed on every turn).
* SEARCH/REPLACE edit replies (``EDIT_BLOCKS_FORMAT``, ``apply_edit_blocks``, ``code_from_reply``): an edit or a
  repair of a 600-line assembly is a few changed lines; asking for them instead of the whole program cuts the
  reply from ~8 k output tokens to a few hundred, which is most of the wall time of an edit turn.
* ``LatencyModelClient``: a stand-in for the API that replays given replies with a latency model (time to first
  token + output tokens / speed), for timing the loop without a key (genloop_bench).
"""

from __future__ import annotations

import asyncio
import contextvars
import os
import re
import time
from contextlib import contextmanager
from types import SimpleNamespace
from typing import Any, Dict, Iterator, List, Optional, Tuple

# ---------------------------------------------------------------------------
# Trace
# ---------------------------------------------------------------------------

_TRACE: contextvars.ContextVar = contextvars.ContextVar("studio_trace", default=None)
_CALL: contextvars.ContextVar = contextvars.ContextVar("studio_llm_call", default=None)


def trace_begin() -> Dict[str, Any]:
    """Start a fresh timeline for this job (one per generate / edit stream)."""
    tr = {"t0": time.time(), "events": []}
    _TRACE.set(tr)
    return tr


def current_trace() -> Optional[Dict[str, Any]]:
    return _TRACE.get()


def record(kind: str, start: float, **data) -> Dict[str, Any]:
    tr = _TRACE.get()
    rec = {"kind": kind, "at": round(start - tr["t0"], 2) if tr else 0.0, "s": round(time.time() - start, 2), **data}
    if tr is not None:
        tr["events"].append(rec)
    return rec


@contextmanager
def span(kind: str, **data) -> Iterator[Dict[str, Any]]:
    """Time a block: ``with span("build", quick=True) as rec: ...`` (rec can take more fields inside)."""
    t = time.time()
    extra: Dict[str, Any] = dict(data)
    try:
        yield extra
    finally:
        record(kind, t, **extra)


@contextmanager
def llm_call(purpose: str, cache_tail: bool = True, model: Optional[str] = None, on_text=None) -> Iterator[None]:
    """Label the model calls inside the block (``purpose`` goes in the trace). ``cache_tail=False`` for one-shot
    calls (critique, clarify, ideas): only the system prompt is cached, the request itself is not written to the
    cache (a write costs 1.25x and nothing would read it). ``model`` overrides the model for these calls;
    ``on_text(delta)`` gets the visible text as it streams (a test double that does not stream calls it once)."""
    tok = _CALL.set({"purpose": purpose, "cache_tail": cache_tail, "model": model, "on_text": on_text})
    try:
        yield
    finally:
        _CALL.reset(tok)


# $ per million tokens (input, output) at standard speed, Nov 2026 list prices; fast mode is 2x on Opus 5.5 / Fable 5.2.
# Cache writes (5 min) cost 1.25x input, cache reads 0.05x on Opus 5.5 / Sonnet 5.5 and 0.025x on Fable 5.2.
PRICES = {"claude-opus-5-5": (4.0, 20.0, 0.05), "claude-fable-5-2": (8.0, 40.0, 0.025), "claude-mythos-5-2": (8.0, 40.0, 0.025),
          "claude-sonnet-5-5": (2.0, 10.0, 0.05), "claude-haiku-5-5": (0.10, 0.50, 0.1), "claude-opus-5": (5.0, 25.0, 0.1),
          "claude-fable-5": (10.0, 50.0, 0.1), "claude-fable-5-1": (10.0, 50.0, 0.025)}


def call_cost(e: Dict[str, Any]) -> Optional[float]:
    """Estimated $ of one traced call (None for an unknown model or no usage)."""
    pr = PRICES.get(str(e.get("model")))
    if not pr or e.get("output_tokens") is None:
        return None
    i, o, rd = pr
    mult = 2.0 if e.get("speed") == "fast" else 1.0
    tok = lambda k: int(e.get(k) or 0)
    return mult * (tok("input_tokens") * i + tok("cache_creation_input_tokens") * i * 1.25
                   + tok("cache_read_input_tokens") * i * rd + tok("output_tokens") * o) / 1e6


def summarize(tr: Optional[Dict[str, Any]]) -> Dict[str, Any]:
    """Totals per kind (seconds, calls, tokens) for a trace: what the bench and the result payload report."""
    if not tr:
        return {}
    out: Dict[str, Any] = {"wall_s": round(time.time() - tr["t0"], 1), "by_kind": {}, "llm": {}}
    for e in tr["events"]:
        k = out["by_kind"].setdefault(e["kind"], {"n": 0, "s": 0.0})
        k["n"] += 1
        k["s"] = round(k["s"] + e["s"], 2)
        if e["kind"] == "llm":
            t = out["llm"]
            for f in ("input_tokens", "output_tokens", "cache_read_input_tokens", "cache_creation_input_tokens"):
                t[f] = t.get(f, 0) + int(e.get(f) or 0)
            c = call_cost(e)
            if c is not None:
                t["cost_usd"] = round(t.get("cost_usd", 0.0) + c, 4)
    return out


# ---------------------------------------------------------------------------
# One model turn
# ---------------------------------------------------------------------------

PROMPT_CACHE = os.getenv("STUDIO_PROMPT_CACHE", "1") != "0"
# Fast mode: the same model at up to 2.5x the output speed, at 2x the price (Opus 5.5: $8 / $40 per MTok). Opt in
# with STUDIO_SPEED=fast; STUDIO_SPEED_FOR limits it to calls whose purpose starts with one of the listed prefixes
# (e.g. "annotate,edit" for the interactive edits only). Only sent to models that support it (no beta header needed
# for these); a 429 / 529 at fast speed falls back to standard speed (a cold cache: speeds do not share prefixes).
FAST_MODELS = {"claude-opus-5-5", "claude-fable-5-2", "claude-mythos-5-2"}


def _fast_for(purpose: str, model: str) -> bool:
    if os.getenv("STUDIO_SPEED", "standard") != "fast" or model not in FAST_MODELS:
        return False
    only = [x.strip() for x in os.getenv("STUDIO_SPEED_FOR", "").split(",") if x.strip()]
    return not only or any(purpose.startswith(x) for x in only)


_AUTO_CACHE_OK = [True]          # set False for the process if the API ever rejects top-level cache_control


def request_kwargs(model: str, system: str, messages: List[Dict[str, Any]], max_tokens: int,
                   cache_tail: bool = True) -> Dict[str, Any]:
    """The Messages request. With caching on, the system prompt is one cached block (shared by every job: the same
    bytes every time), and for conversations that continue (generate -> repairs, edits) the whole request is cached
    too (top-level automatic caching marks its last block), so the next turn reads everything up to its new
    feedback from the cache. Messages are passed unchanged."""
    kw: Dict[str, Any] = dict(model=model, max_tokens=max_tokens, messages=messages)
    if PROMPT_CACHE:
        kw["system"] = [{"type": "text", "text": system, "cache_control": {"type": "ephemeral"}}]
        if cache_tail and _AUTO_CACHE_OK[0]:
            kw["extra_body"] = {"cache_control": {"type": "ephemeral"}}
    else:
        kw["system"] = system
    return kw


async def _send(once, client, kwargs, fast: bool):
    """One request at fast speed (a 429 / 529 there: standard speed instead of waiting) or at standard speed.
    Returns (message, speed used)."""
    if fast:
        kw_fast = {**kwargs, "extra_body": {**(kwargs.get("extra_body") or {}), "speed": "fast"}}
        no_retry = client.with_options(max_retries=0) if hasattr(client, "with_options") else client
        try:
            return await once(kw_fast, no_retry), "fast"
        except Exception as e:
            if getattr(e, "status_code", None) not in (429, 529):
                raise
    return await once(kwargs, client), "standard"


async def ask(client, system: str, messages: List[Dict[str, Any]], max_tokens: int, model: str) -> str:
    """One model turn, streamed (the SDK refuses long non-streaming requests; streaming also gives the time to the
    first token). Records an ``llm`` event in the trace. Test doubles without ``messages.stream`` use ``create``."""
    call = _CALL.get() or {}
    model = call.get("model") or model
    on_text = call.get("on_text")
    kwargs = request_kwargs(model, system, messages, max_tokens, call.get("cache_tail", True))
    fast = _fast_for(call.get("purpose", ""), model)
    t0 = time.time()
    first = first_text = None

    async def once(kw, cl):
        nonlocal first, first_text
        stream = getattr(cl.messages, "stream", None)
        if stream is None:                                          # test doubles
            return await cl.messages.create(**kw)
        async with stream(**kw) as s:
            async for ev in s:
                if first is None:
                    first = time.time()
                if first_text is None and getattr(ev, "type", "") == "content_block_start" \
                        and getattr(getattr(ev, "content_block", None), "type", "") == "text":
                    first_text = time.time()
                if on_text is not None and getattr(ev, "type", "") == "content_block_delta" \
                        and getattr(getattr(ev, "delta", None), "type", "") == "text_delta":
                    on_text(ev.delta.text)
            return await s.get_final_message()

    speed = "standard"
    try:
        msg, speed = await _send(once, client, kwargs, fast)
    except Exception as e:                  # an API that rejects top-level (automatic) caching: once, without it
        if getattr(e, "status_code", None) != 400 or "cache_control" not in str(e) or "extra_body" not in kwargs:
            raise
        _AUTO_CACHE_OK[0] = False
        kwargs = {k: v for k, v in kwargs.items() if k != "extra_body"}
        first = first_text = None
        msg, speed = await _send(once, client, kwargs, fast)
    text = "\n".join(b.text for b in msg.content if getattr(b, "type", "") == "text")
    if on_text is not None and getattr(client.messages, "stream", None) is None:
        on_text(text)
    u = getattr(msg, "usage", None)
    record("llm", t0, purpose=call.get("purpose", "?"), model=model,
           ttft=round(first - t0, 2) if first else None,
           first_text=round(first_text - t0, 2) if first_text else None,
           input_tokens=getattr(u, "input_tokens", None), output_tokens=getattr(u, "output_tokens", None),
           cache_read_input_tokens=getattr(u, "cache_read_input_tokens", None),
           cache_creation_input_tokens=getattr(u, "cache_creation_input_tokens", None),
           stop=getattr(msg, "stop_reason", None), out_chars=len(text), speed=getattr(u, "speed", None) or speed)
    return text


# ---------------------------------------------------------------------------
# SEARCH/REPLACE edit replies
# ---------------------------------------------------------------------------

EDIT_BLOCKS_FORMAT = r"""REPLY FORMAT (this replaces the reply format asked for above): first one short line saying what you
changed; then the changes as SEARCH/REPLACE blocks against the CURRENT CODE, as many as needed, in this exact form:

<<<<<<< SEARCH
lines copied exactly from the CURRENT CODE (indentation included), enough of them to be unique
=======
the lines that replace them
>>>>>>> REPLACE

Blocks apply in order, each to the code as the blocks before it left it. Do not repeat code that does not change.
Update every place the change reaches (parameters, derived values, SPEC, parts). If the change rewrites most of the
program, return the COMPLETE program in one ```python block instead of blocks."""

# markers are whole lines (a program's own "# =====" section rules must not end a block); an empty side is allowed
_BLOCK = re.compile(r"^[ \t]*<{5,9} ?SEARCH[^\n]*\n(.*?)^={5,9}[ \t]*\n(.*?)^[ \t]*>{5,9} ?REPLACE[ \t]*$", re.S | re.M)


def _blocks(text: str) -> List[Tuple[str, str]]:
    return [(a[:-1] if a.endswith("\n") else a, b[:-1] if b.endswith("\n") else b) for a, b in _BLOCK.findall(text or "")]


def has_edit_blocks(text: str) -> bool:
    return bool(_BLOCK.search(text or ""))


def _norm(line: str) -> str:
    return line.rstrip()


def _line_hits(code: str, search: str) -> List[int]:
    """Start offsets where ``search`` occurs without cutting through a token at either end: 'W = 5' must not hit
    'W = 50', 'R = 5' must not hit 'BOSS_R = 5'; a SEARCH may still end mid-line (before a space, a comma...)."""
    word = lambda c: c.isalnum() or c in "_."
    hits, i = [], code.find(search)
    while i >= 0:
        end = i + len(search)
        ok_start = i == 0 or not (word(code[i - 1]) and word(search[0]))
        ok_end = end == len(code) or not (word(code[end]) and word(search[-1]))
        if ok_start and ok_end:
            hits.append(i)
        i = code.find(search, i + 1)
    return hits


def _apply_one(code: str, search: str, replace: str) -> Tuple[Optional[str], str]:
    if not search.strip():
        return None, "empty SEARCH section"
    hits = _line_hits(code, search)                 # token-bounded: 'W = 5' must not hit 'W = 50' or 'BOSS_W = 5'
    if len(hits) == 1:
        i = hits[0]
        return code[:i] + replace + code[i + len(search):], ""
    if len(hits) > 1:
        return None, f"SEARCH text occurs {len(hits)} times (add surrounding lines to make it unique)"
    # tolerate trailing-whitespace differences, matching whole lines
    lines, s_lines = code.split("\n"), [_norm(x) for x in search.split("\n")]
    while s_lines and not s_lines[-1]:
        s_lines.pop()
    while s_lines and not s_lines[0]:
        s_lines.pop(0)
    hits = [i for i in range(len(lines) - len(s_lines) + 1)
            if [_norm(x) for x in lines[i:i + len(s_lines)]] == s_lines]
    if len(hits) == 1:
        i = hits[0]
        rep = replace.split("\n")
        while rep and not rep[-1].strip():
            rep.pop()
        return "\n".join(lines[:i] + rep + lines[i + len(s_lines):]), ""
    if len(hits) > 1:
        return None, f"SEARCH text occurs {len(hits)} times (add surrounding lines to make it unique)"
    first = s_lines[0].strip() if s_lines else ""
    return None, f"SEARCH text not found in the current code (first line: {first[:80]!r})"


def apply_edit_blocks(code: str, text: str) -> Tuple[Optional[str], List[str]]:
    """Apply every SEARCH/REPLACE block in ``text`` to ``code``. Returns (new code, []) or (None, [why each block
    failed]); all or nothing, so a half-applied edit never builds."""
    blocks = _blocks(text)
    if not blocks:
        return None, ["no SEARCH/REPLACE blocks"]
    errors = []
    for k, (search, replace) in enumerate(blocks, 1):
        new, why = _apply_one(code, search, replace)
        if new is None:
            errors.append(f"block {k}: {why}")
        else:
            code = new
    return (None, errors) if errors else (code if code.endswith("\n") else code + "\n", [])


def code_from_reply(text: str, old_code: str, extract_code) -> Tuple[str, List[str]]:
    """The program a reply asks for: the edit blocks applied to ``old_code``, or the full ```python block when the
    reply has one and no blocks. Returns (code or "", errors)."""
    if has_edit_blocks(text):
        new, errs = apply_edit_blocks(old_code, text)
        return (new or ""), errs
    return extract_code(text), []


def summary_line(text: str) -> str:
    """The reply's first non-empty line before any code / edit block (the "what I changed" line)."""
    for line in (text or "").splitlines():
        s = line.strip()
        if s.startswith(("```", "<<<<<<<")):
            break
        if s:
            return s[:300]
    return ""


# ---------------------------------------------------------------------------
# Latency-model stand-in for the API (timing the loop without a key)
# ---------------------------------------------------------------------------

class LatencyModelClient:
    """Replays ``replies`` (strings, or callables (kwargs) -> string) with a latency model of the real API:
    time to first token = ``ttft_s`` + uncached input tokens / ``prefill_tps`` (cached tokens are nearly free), then
    (thinking + visible) output tokens at ``otps`` tokens/s. Token counts are estimated at 3.6 characters per token.
    Cache behaviour follows the API: a request's prefix is a cache hit when an earlier request wrote it."""

    def __init__(self, replies, ttft_s: float = 2.0, prefill_tps: float = 8000.0, otps: float = 60.0,
                 thinking_tokens: int = 1500, default_reply: str = '{"pass": true, "issues": []}', scale: float = 1.0):
        self.replies = list(replies)
        self.ttft_s, self.prefill_tps, self.otps = ttft_s, prefill_tps, otps
        self.thinking_tokens, self.default_reply, self.scale = thinking_tokens, default_reply, scale
        self.calls: List[Dict[str, Any]] = []
        self._cached: List[str] = []
        self.messages = SimpleNamespace(create=self._create)

    @staticmethod
    def _text_of(kw) -> List[str]:
        parts = []
        sysb = kw.get("system")
        parts.append(sysb if isinstance(sysb, str) else "".join(b.get("text", "") for b in sysb or []))
        for m in kw.get("messages") or []:
            c = m.get("content")
            if isinstance(c, str):
                parts.append(c)
            else:
                for b in c or []:
                    parts.append(b.get("text", "") if b.get("type") == "text" else "[image" + str(len(str(b)) // 1000) + "]")
        return parts

    async def _create(self, **kw):
        self.calls.append(kw)
        r = self.replies.pop(0) if self.replies else self.default_reply
        text = r(kw) if callable(r) else r
        parts = self._text_of(kw)
        cache_on = isinstance(kw.get("system"), list)
        total = sum(len(p) for p in parts)
        hit = 0
        if cache_on:
            prefix = ""
            for p in parts:                                   # longest earlier-written prefix (block granularity)
                prefix += p
                if prefix in self._cached:
                    hit = len(prefix)
            self._cached.append(parts[0])                     # the system block is always written
            if (kw.get("extra_body") or {}).get("cache_control"):
                self._cached.append("".join(parts))
        n_in, n_hit = total / 3.6, hit / 3.6
        n_out = len(text) / 3.6 + self.thinking_tokens
        wait = self.ttft_s + (n_in - n_hit) / self.prefill_tps + n_out / self.otps
        await asyncio.sleep(wait * self.scale)
        usage = SimpleNamespace(input_tokens=int(n_in - n_hit), output_tokens=int(n_out),
                                cache_read_input_tokens=int(n_hit), cache_creation_input_tokens=0)
        return SimpleNamespace(content=[SimpleNamespace(type="text", text=text)], usage=usage, stop_reason="end_turn",
                               simulated_s=wait)


async def stream_until(task: "asyncio.Task", q: "asyncio.Queue", seen: str, marker: str = "```") -> Tuple[str, bool]:
    """Read text deltas from ``q`` (fed by an ``on_text`` callback) until ``marker`` appears or ``task`` ends.
    Returns (text so far, marker seen)."""
    while marker not in seen:
        if task.done() and q.empty():
            return seen, False
        get = asyncio.ensure_future(q.get())
        done, _ = await asyncio.wait({task, get}, return_when=asyncio.FIRST_COMPLETED)
        if get in done:
            seen += get.result()
        else:
            get.cancel()
    return seen, True
