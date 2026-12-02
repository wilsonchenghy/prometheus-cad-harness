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
PY="${PYTHON:-python3}"
"$PY" -c 'import sys; sys.exit(0 if sys.version_info >= (3, 10) else 1)' \
  || { echo "Python 3.10+ needed (found $("$PY" --version 2>&1)). Set PYTHON=/path/to/python3.x"; exit 1; }
if [ "$(uname -s)" = Darwin ] && [ "$(uname -m)" = arm64 ] && [ "$("$PY" -c 'import platform; print(platform.machine())')" != arm64 ]; then
  echo "$PY is an Intel (x86_64) Python running under Rosetta: several wheels (mujoco) have no build for it."
  echo "Use an arm64 Python: PYTHON=/opt/homebrew/bin/python3 bash install.sh"; exit 1
fi
[ -d .venv ] || "$PY" -m venv .venv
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
