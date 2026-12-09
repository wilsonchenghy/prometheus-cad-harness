# Contributing

1. `bash install.sh`, then `source .venv/bin/activate`.
2. Make the change, with a test in `tests/` that fails without it.
3. `python -m cad_bench.selftest --changed` while you work; `python -m pytest -q tests` (the fast tier, under a minute) after a change; `python -m pytest -q tests --all` (~6 min) before a pull request.
4. A change to a check: run `python -m cad_bench.check_matrix run /tmp/m.json` and
   `python -m cad_bench.check_matrix diff cad_bench/results/check_matrix_baseline.json /tmp/m.json`. Say in the pull
   request what moved and why.
5. A change to how designs look: `python -m cad_bench.quality_bench run OUT`, then `compare` against
   `cad_bench/results/quality_bench_baseline`.

New example designs are welcome: a program in `cad_bench/projects/`, built clean on the full tier, with a line in
`cad_bench/projects/gallery.json` and a picture in `gallery_thumbs/`.
