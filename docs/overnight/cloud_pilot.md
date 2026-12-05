# Cloud pilot: what a cloud session can run

A Claude Code cloud session (claude.ai/code, managed container) ran the harness end to end on 2026-12-05,
starting 07:31 UTC, with a 20-minute budget. Facts only; timings are wall-clock.

## Machine

| | |
|---|---|
| CPUs | 4 (Intel Xeon @ 2.10 GHz, x86_64) |
| RAM | 16 GB total (15.2 GB available at start), no swap |
| Disk free | 52.4 GB |
| OS | Linux 6.18 |
| Python | 3.13.18 at /usr/local/bin/python3.13 |
| Rust | cargo 1.97.0 on PATH; rustup had 1.99.1 (SolidCraft's pinned toolchain) installed |
| Network | HTTPS through an agent proxy with a host allowlist; PyPI and GitHub git reads work, github.com release pages and api.github.com for unattached repositories return 403 |

## 1. `bash install.sh`

OK, **81 s**. Picked the system Python 3.13.18, made `.venv`, installed `requirements.txt` and Chromium 158 for
Playwright. `cad_bench.doctor` reported every row `ok` (build123d 0.13.0 / OCP 8.0.1.1.0, manifold3d, trimesh 4.5.3,
numpy 2.3.2, scipy 1.16.1, shapely 2.2.0, rtree, scikit-fem 12.0.2, pyamg 5.3.0, pypardiso 0.4.7, scikit-image 0.26.0,
psutil, mitsuba 3.9.1 with llvm_ad_rgb + scalar_rgb, pyoidn, playwright, pytest 9.2.0, blend seed 29 entries matching).
The only non-ok row is `ANTHROPIC_API_KEY not set`, which is expected: building and checking needs no key.
Closing line: `Ready: a design round will run.`

A first attempt with `/usr/bin/time -v` failed because GNU time is not installed in the container; plain shell timing
was used instead.

## 2. `.venv/bin/python -m cad_bench.selftest`

OK, **24 s** (pytest reports `67 passed in 22.18s`). Key lines:

```
selftest: the smoke set
............................................Fatal Python error: Segmentation fault
  ... occ_runner.py line 1878 in run_job
  ... test_check_graph.py line 191 in test_a_worker_that_dies_is_reported_not_checked
.......................      [100%]
67 passed in 22.18s
```

The segfault trace is the worker that `test_a_worker_that_dies_is_reported_not_checked` kills on purpose; the test
passes.

## 3. `agent_build cad_bench/projects/phone_stand.py /tmp/ps` twice

Both runs OK (`"ok": true`, tier `quick`, `"error": null`, intent `mechanism`; checks declared unchecked for the
undeclared joints / actuators / torque, looks measures advisory by default).

| Run | Wall time |
|---|---|
| 1 (cold, no `/tmp/ps`) | 59.7 s |
| 2 (warm worker, same program) | 47.5 s |

Caveat: both runs shared the 4 CPUs with the SolidCraft `cargo build --release` from step 4, which was compiling at
full width the whole time. On an idle 4-CPU box these numbers should be lower.

## 4. SolidCraft on Linux

- **Release download: FAILED.** `gh api repos/tangency-labs/solidcraft/releases` returns 403 because the repository is
  not attached to the session's GitHub scope, and `curl https://github.com/tangency-labs/solidcraft/releases/latest`
  and `https://api.github.com/.../releases` return 403 from the proxy. The proxy's anonymous git lane does work:
  `git clone --depth 1 https://github.com/tangency-labs/solidcraft` took **21 s** (17,510 files, workspace version
  0.55.0, pinned `rust-toolchain.toml` channel 1.99.1).
- **`cargo build --release -p solidcraft-cli` from source, first attempt: FAILED after 386 s.** rustup already had
  1.99.1 and fetched crates through the proxy fine (239 crates compiled). At `solidcore-kernel` the compiler was
  `SIGKILL`ed by the kernel OOM killer (the container's shared memory limit; the two phone-stand builds of step 3 were
  running at the same time). Error tail:

  ```
  process didn't exit successfully: `.../rustc --crate-name solidcore_kernel ... -C opt-level=3 -C linker-plugin-lto
  -C codegen-units=16 ...` (signal: 9, SIGKILL: kill)
  warning: build failed, waiting for other jobs to finish...
  ```
- **Second attempt with `-j2`:** started 07:40 UTC after the OOM kill; at 07:49 UTC (the 18-minute mark) it was still compiling (117 crates rebuilt in this attempt, then at `solidcraft-kernel` / `solidcraft-smlib`), peak memory use about 5 GB with two jobs. Not finished inside the 20-minute budget. The attempt was stopped at 07:56 UTC after 16 minutes, still compiling dependencies (`pgp`, `rustls-native-certs`, `pdf-writer`), with no `target/release/solidcraft-cli` produced. Total cargo time across both attempts: about 22 minutes without a binary. Expect a cold release build of solidcraft-cli on 4 CPUs to take well over 15 minutes; a prebuilt Linux binary (or a cargo target cache) is what a cloud session needs.
- **`SOLIDCRAFT_CLI=... pytest -q tests/test_solidcraft.py`:** not run: no `solidcraft-cli` binary was available (no release reachable, source build not finished). Without the CLI the module skips itself (`pytest.skip("solidcraft-cli not installed")`).

## 5. CPUs, RAM

4 CPUs, 16 GB RAM, no swap (details in the Machine table). The OOM kill in step 4 shows the practical ceiling: a
`-C opt-level=3` Rust kernel crate plus two warm CAD workers do not fit together in 16 GB.

## 6. Can a cloud session push a branch and open a PR?

The session has `gh` with REST access to `wilsonchenghy/prometheus-cad-harness` (`permissions: push, maintain, admin`), and this file was committed on branch `cloud/pilot-check` and pushed from the session; the PR was opened with `gh api repos/.../pulls` (GraphQL, and so `gh pr create`, is refused in this environment). Whether the push to a branch outside the session's assigned `claude/...` branch was accepted is recorded in the PR itself: if you are reading this on GitHub, it was.

## Summary

| Step | Result | Time |
|---|---|---|
| 1 `bash install.sh` | OK | 81 s |
| 2 `cad_bench.selftest` | OK, 67 passed | 24 s |
| 3 phone_stand build, run 1 / run 2 | OK / OK | 59.7 s / 47.5 s (CPU shared with cargo) |
| 4a SolidCraft release download | FAILED (403 through proxy) | - |
| 4b SolidCraft clone | OK | 21 s |
| 4c `cargo build --release -p solidcraft-cli` (4 jobs) | FAILED (OOM SIGKILL at solidcore-kernel) | 386 s |
| 4d same with `-j2` | NOT FINISHED, stopped | 16 min, still compiling deps |
| 4e `tests/test_solidcraft.py` | NOT RUN | - |
| 5 CPUs / RAM | 4 / 16 GB | - |
| 6 push branch + open PR | see PR | - |
