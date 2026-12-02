#!/usr/bin/env bash
# Prometheus CAD: clone (when run outside a clone), make .venv, install everything, report what this machine has.
#   bash install.sh                (from a clone)
#   curl -fsSL https://raw.githubusercontent.com/wilsonchenghy/prometheus-cad-harness/main/install.sh | bash
#   ... install.sh --skill         (also the Claude Code skill in ~/.claude/skills/prometheus-cad)
# Installs no system software: `python -m cad_bench.doctor` lists anything missing with the command to add it.
set -euo pipefail
SKILL=0
for a in "$@"; do [ "$a" = "--skill" ] && SKILL=1; done
HERE="$(cd "$(dirname "${BASH_SOURCE[0]:-$0}")" 2>/dev/null && pwd || true)"
if [ -z "$HERE" ] || [ ! -f "$HERE/cad_bench/agent_build.py" ]; then
  HERE="${PROMETHEUS_CAD_DIR:-$HOME/prometheus-cad-harness}"
  [ -d "$HERE/.git" ] || git clone --depth 1 https://github.com/wilsonchenghy/prometheus-cad-harness "$HERE"
fi
cd "$HERE"
# a Python build123d supports (3.11-3.14), native to this machine (an Intel Python under Rosetta has no mujoco wheel)
NATIVE="$(uname -m)"                                    # (Apple silicon reports itself even to a Rosetta shell:)
[ "$(sysctl -n hw.optional.arm64 2>/dev/null)" = 1 ] && NATIVE=arm64
ok_py() { "$1" -c 'import sys, platform
v = sys.version_info[:2]
sys.exit(0 if (3, 11) <= v < (3, 15) and platform.machine() == sys.argv[1] else 1)' "$NATIVE" 2>/dev/null; }
PY=""
for c in ${PYTHON:-} python3.13 python3.12 python3.14 python3.11 python3; do
  if command -v "$c" >/dev/null 2>&1 && ok_py "$(command -v "$c")"; then PY="$(command -v "$c")"; break; fi
done
if [ -z "$PY" ] && command -v uv >/dev/null 2>&1; then
  uv python install 3.13 >/dev/null && PY="$(uv python find 3.13)"
fi
if [ -z "$PY" ]; then
  echo "No suitable Python: build123d needs 3.11-3.14, native to this machine (not an Intel one under Rosetta)."
  echo "Install one (brew install python@3.13, or https://docs.astral.sh/uv/) and run again, or set PYTHON=/path/to/python3.x"
  exit 1
fi
[ -x .venv/bin/python ] && ! ok_py .venv/bin/python && rm -rf .venv     # (a .venv made by an unsuitable Python)
[ -d .venv ] || "$PY" -m venv .venv
echo "Python: $("$PY" --version) ($PY)"
.venv/bin/python -m pip install --quiet --upgrade pip
.venv/bin/python -m pip install --quiet -r requirements.txt
.venv/bin/python -m playwright install chromium >/dev/null 2>&1 || echo "Chromium for screenshots not installed: .venv/bin/python -m playwright install chromium"
if [ "$SKILL" = 1 ]; then
  DEST="${CLAUDE_CONFIG_DIR:-$HOME/.claude}/skills/prometheus-cad"
  mkdir -p "$DEST"
  sed "s#{{REPO}}#$HERE#g" .claude/skills/prometheus-cad/SKILL.md > "$DEST/SKILL.md"
  echo "Claude Code skill installed: $DEST"
fi
.venv/bin/python -m cad_bench.doctor || true
echo
echo "Installed in $HERE. Open the example gallery: cd $HERE && .venv/bin/python -m cad_bench.studio_view"
