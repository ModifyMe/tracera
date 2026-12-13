#!/usr/bin/env bash
# Reproducible Tracera vs KiCad benchmark harness.
#
# Measures across 6 representative 2L/4L boards:
#   1. Source size & LLM token efficiency (.trc vs KiCad 8 .kicad_pcb + .kicad_sch + .kicad_pro)
#   2. End-to-end build latency & Peak RSS (tracera eval, full fab+KiCad+PNG bundle, tracera lint on .kicad_pcb)
#   3. Tier-2 plugin timings (parts cold one-shot vs warm persistent worker vs session cache hit;
#      --export ibom, ipc356, gltf-detailed, step-detailed, specctra-dsn; lint --allow-plugins manufacturing)
#   4. Optional kicad-cli sch erc + pcb drc (--refill-zones --schematic-parity) if kicad-cli is
#      installed locally OR TRACERA_BENCH_DOCKER=1 (uses kicad/kicad:8.0.9)
#
# Environment variables:
#   TRACERA_BIN            Path to tracera binary (default: ./target/release/tracera)
#   TRACERA_BENCH_RUNS     Timed iterations per measurement (default: 5)
#   TRACERA_BENCH_WARMUP   Warmup iterations before timing (default: 1)
#   TRACERA_BENCH_DOCKER   Set to 1 to run kicad-cli inside Docker (kicad/kicad:8.0.9)
#   TRACERA_BENCH_IMAGE    Docker image for KiCad (default: kicad/kicad:8.0.9)
#   TRACERA_BENCH_JSON     Optional path to write raw JSON benchmark results

set -euo pipefail

ROOT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
cd "$ROOT_DIR"

TRACERA_BIN="${TRACERA_BIN:-$ROOT_DIR/target/release/tracera}"
TRACERA_BENCH_RUNS="${TRACERA_BENCH_RUNS:-5}"
TRACERA_BENCH_WARMUP="${TRACERA_BENCH_WARMUP:-1}"
TRACERA_BENCH_DOCKER="${TRACERA_BENCH_DOCKER:-0}"
TRACERA_BENCH_IMAGE="${TRACERA_BENCH_IMAGE:-kicad/kicad:8.0.9}"
TRACERA_BENCH_JSON="${TRACERA_BENCH_JSON:-}"

if [[ ! -x "$TRACERA_BIN" ]]; then
  echo "ERROR: Tracera release binary not found at $TRACERA_BIN" >&2
  echo "Build it first with: cargo build --release" >&2
  exit 1
fi

if ! command -v python3 >/dev/null 2>&1; then
  echo "ERROR: python3 is required to run this benchmark." >&2
  exit 1
fi

TMP_DIR="$(mktemp -d "${TMPDIR:-/tmp}/tracera-bench.XXXXXX")"
DOCKER_CID=""

cleanup() {
  if [[ -n "$DOCKER_CID" ]]; then
    docker rm -f "$DOCKER_CID" >/dev/null 2>&1 || true
  fi
  rm -rf "$TMP_DIR"
}
trap cleanup EXIT

export ROOT_DIR TRACERA_BIN TRACERA_BENCH_RUNS TRACERA_BENCH_WARMUP
export TRACERA_BENCH_DOCKER TRACERA_BENCH_IMAGE TRACERA_BENCH_JSON TMP_DIR

python3 - <<'PY'
import json
import os
import platform
import shutil
import statistics
import subprocess
import sys
import time
from pathlib import Path

ROOT = Path(os.environ["ROOT_DIR"])
TRACERA = os.environ["TRACERA_BIN"]
RUNS = max(1, int(os.environ.get("TRACERA_BENCH_RUNS", "5")))
WARMUP = max(0, int(os.environ.get("TRACERA_BENCH_WARMUP", "1")))
USE_DOCKER = os.environ.get("TRACERA_BENCH_DOCKER", "0") == "1"
DOCKER_IMAGE = os.environ.get("TRACERA_BENCH_IMAGE", "kicad/kicad:8.0.9")
JSON_OUT = os.environ.get("TRACERA_BENCH_JSON", "")
TMP = Path(os.environ["TMP_DIR"])
PLUGIN_DIR = ROOT / "plugins"

BOARDS = [
    ("examples/sensor_breakout.trc", "2L", 7, 4),
    ("examples/usbc_uart_bridge.trc", "2L", 15, 10),
    ("exercises/ex05_usbc_pro_controller.trc", "2L", 26, 18),
    ("exercises/ex06_4l_mixed_signal.trc", "4L 7628", 28, 19),
    ("exercises/ex07_4l_industrial_daq_lqfp32.trc", "4L 7628", 38, 27),
    ("exercises/ex09_4l_compact_imu_hub_3313.trc", "4L 3313", 32, 19),
]

def cpu_model():
    if sys.platform == "linux":
        try:
            for line in Path("/proc/cpuinfo").read_text().splitlines():
                if line.startswith("model name"):
                    return line.split(":", 1)[1].strip()
        except OSError:
            pass
    elif sys.platform == "darwin":
        try:
            return subprocess.check_output(["sysctl", "-n", "machdep.cpu.brand_string"], text=True).strip()
        except Exception:
            pass
    return platform.processor() or platform.machine()

def rss_kib_from_rusage(ru):
    # Linux reports ru_maxrss in KiB; macOS reports bytes.
    if sys.platform == "darwin":
        return ru.ru_maxrss / 1024.0
    return float(ru.ru_maxrss)

def run_timed_cmd(cmd, stdin_bytes=None, cwd=None):
    """Run a subprocess, capturing exact wall time (ms) and Peak RSS (KiB) via os.wait4."""
    t0 = time.perf_counter()
    proc = subprocess.Popen(
        cmd,
        stdin=subprocess.PIPE if stdin_bytes is not None else subprocess.DEVNULL,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=cwd or str(ROOT),
    )
    if stdin_bytes is not None:
        assert proc.stdin is not None
        proc.stdin.write(stdin_bytes)
        proc.stdin.close()
    stdout = proc.stdout.read() if proc.stdout else b""
    stderr = proc.stderr.read() if proc.stderr else b""
    _, status, rusage = os.wait4(proc.pid, 0)
    elapsed_ms = (time.perf_counter() - t0) * 1000.0
    if hasattr(os, "waitstatus_to_exitcode"):
        rc = os.waitstatus_to_exitcode(status)
    else:
        rc = os.WEXITSTATUS(status) if os.WIFEXITED(status) else -os.WTERMSIG(status)
    if rc != 0:
        raise RuntimeError(
            f"Command failed (rc={rc}): {' '.join(cmd)}\n"
            f"stdout: {stdout.decode(errors='replace')}\n"
            f"stderr: {stderr.decode(errors='replace')}"
        )
    return elapsed_ms, rss_kib_from_rusage(rusage), stdout.decode(errors="replace")

def bench_cmd(cmd, runs=RUNS, warmup=WARMUP, stdin_bytes=None, cwd=None):
    for _ in range(warmup):
        run_timed_cmd(cmd, stdin_bytes=stdin_bytes, cwd=cwd)
    times = []
    rss_vals = []
    last_out = ""
    for _ in range(runs):
        ms, rss_kib, out = run_timed_cmd(cmd, stdin_bytes=stdin_bytes, cwd=cwd)
        times.append(ms)
        rss_vals.append(rss_kib)
        last_out = out
    return {
        "median_ms": statistics.median(times),
        "min_ms": min(times),
        "max_ms": max(times),
        "peak_rss_mib": max(rss_vals) / 1024.0,
        "runs_ms": [round(t, 2) for t in times],
        "sample_out": last_out.strip(),
    }

def count_file(path: Path):
    data = path.read_bytes()
    lines = data.count(b"\n") + (0 if data.endswith(b"\n") or len(data) == 0 else 1)
    return len(data), lines

def est_tokens(nbytes: int) -> int:
    return round(nbytes / 4.0)

bin_bytes = Path(TRACERA).stat().st_size
bun_path = shutil.which("bun")
bun_ver = None
if bun_path:
    try:
        bun_ver = subprocess.check_output([bun_path, "--version"], text=True).strip()
    except Exception:
        bun_ver = "unknown"

kicad_local = shutil.which("kicad-cli")
kicad_mode = None
kicad_ver = None
docker_cid = None

if kicad_local:
    kicad_mode = "local"
    kicad_ver = subprocess.check_output([kicad_local, "--version"], text=True).strip()
elif USE_DOCKER and shutil.which("docker"):
    kicad_mode = "docker"
    # Launch a single persistent container so docker startup does not distort per-board kicad-cli timing
    cid = subprocess.check_output(
        [
            "docker", "run", "-d", "--rm",
            "-v", f"{TMP}:/work",
            "--entrypoint", "sleep",
            DOCKER_IMAGE, "600",
        ],
        text=True,
    ).strip()
    docker_cid = cid
    kicad_ver = subprocess.check_output(["docker", "exec", cid, "kicad-cli", "--version"], text=True).strip()

results = {
    "env": {
        "os": f"{platform.system()} {platform.release()} ({platform.machine()})",
        "cpu": cpu_model(),
        "cores": os.cpu_count(),
        "tracera_bin_bytes": bin_bytes,
        "tracera_bin_mib": round(bin_bytes / (1024 * 1024), 2),
        "bun_version": bun_ver,
        "kicad_mode": kicad_mode,
        "kicad_version": kicad_ver,
        "runs": RUNS,
        "warmup": WARMUP,
    },
    "size_comparison": [],
    "build_latency": [],
    "plugins": {},
    "kicad_cli": [],
}

print("# Tracera vs KiCad Reproducible Benchmark Report")
print()
print(f"- **Host:** `{results['env']['os']}` · `{results['env']['cpu']}` ({results['env']['cores']} logical CPUs)")
print(f"- **Tracera Binary:** `{TRACERA}` — **{bin_bytes:,} bytes ({bin_bytes / (1024*1024):.2f} MiB)**")
print(f"- **Timing Protocol:** median of `{RUNS}` runs after `{WARMUP}` warmup run(s); Peak RSS via `os.wait4` (`ru_maxrss`)")
if bun_ver:
    print(f"- **Plugin Runtime:** Bun `v{bun_ver}` (`{PLUGIN_DIR}`)")
if kicad_mode:
    src_note = f"Docker `{DOCKER_IMAGE}`" if kicad_mode == "docker" else "local PATH"
    print(f"- **KiCad CLI:** `kicad-cli {kicad_ver}` ({src_note})")
else:
    print("- **KiCad CLI:** not installed locally (re-run with `TRACERA_BENCH_DOCKER=1` to include live `kicad/kicad:8.0.9` Docker timings)")
print()

# ---------------------------------------------------------------------------
# 1 & 2. Export KiCad files + Source Size / Token Ratio + Latency / Peak RSS
# ---------------------------------------------------------------------------
exported_paths = {}

for rel_path, stackup, parts, nets in BOARDS:
    board_path = ROOT / rel_path
    slug = rel_path.replace("/", "__").replace(".trc", "")
    bdir = TMP / slug
    bdir.mkdir(parents=True, exist_ok=True)

    gerber_zip = bdir / "gerbers.zip"
    kicad_pcb = bdir / f"{slug}.kicad_pcb"
    kicad_sch = bdir / f"{slug}.kicad_sch"
    kicad_pro = bdir / f"{slug}.kicad_pro"
    preview_png = bdir / "preview.png"
    sch_png = bdir / "sch.png"

    # Benchmark 1: tracera eval (parse + FP gen + autoroute + pours + ERC + DRC)
    eval_stat = bench_cmd([TRACERA, "eval", "--strict", str(board_path)])

    # Benchmark 2: full fab + KiCad + PNG render bundle
    bundle_cmd = [
        TRACERA, "eval", "--strict",
        "--out", str(gerber_zip),
        "--kicad", str(kicad_pcb),
        "--kicad-sch", str(kicad_sch),
        "--render", str(preview_png),
        "--schematic", str(sch_png),
        str(board_path),
    ]
    bundle_stat = bench_cmd(bundle_cmd)

    # Benchmark 3: tracera lint on exported .kicad_pcb (apples-to-apples DRC-only comparison)
    rules_preset = "jlcpcb_4l" if stackup.startswith("4L") else "jlcpcb_2l"
    lint_kicad_stat = bench_cmd([TRACERA, "lint", "--rules", rules_preset, str(kicad_pcb)])

    exported_paths[rel_path] = (slug, kicad_pcb, kicad_sch, kicad_pro)

    trc_b, trc_l = count_file(board_path)
    pcb_b, pcb_l = count_file(kicad_pcb)
    sch_b, sch_l = count_file(kicad_sch)
    pro_b, pro_l = count_file(kicad_pro) if kicad_pro.exists() else (0, 0)
    k_tot_b = pcb_b + sch_b + pro_b
    k_tot_l = pcb_l + sch_l + pro_l
    ratio = k_tot_b / trc_b if trc_b else 0.0

    results["size_comparison"].append({
        "board": rel_path,
        "stackup": stackup,
        "parts": parts,
        "nets": nets,
        "trc_bytes": trc_b,
        "trc_lines": trc_l,
        "trc_tokens": est_tokens(trc_b),
        "kicad_pcb_bytes": pcb_b,
        "kicad_pcb_lines": pcb_l,
        "kicad_sch_bytes": sch_b,
        "kicad_sch_lines": sch_l,
        "kicad_pro_bytes": pro_b,
        "kicad_pro_lines": pro_l,
        "kicad_total_bytes": k_tot_b,
        "kicad_total_lines": k_tot_l,
        "kicad_total_tokens": est_tokens(k_tot_b),
        "ratio": round(ratio, 1),
    })

    results["build_latency"].append({
        "board": rel_path,
        "stackup": stackup,
        "parts": parts,
        "nets": nets,
        "eval_median_ms": round(eval_stat["median_ms"], 1),
        "eval_min_ms": round(eval_stat["min_ms"], 1),
        "eval_max_ms": round(eval_stat["max_ms"], 1),
        "eval_rss_mib": round(eval_stat["peak_rss_mib"], 1),
        "bundle_median_ms": round(bundle_stat["median_ms"], 1),
        "bundle_min_ms": round(bundle_stat["min_ms"], 1),
        "bundle_max_ms": round(bundle_stat["max_ms"], 1),
        "bundle_rss_mib": round(bundle_stat["peak_rss_mib"], 1),
        "lint_kicad_median_ms": round(lint_kicad_stat["median_ms"], 1),
        "lint_kicad_rss_mib": round(lint_kicad_stat["peak_rss_mib"], 1),
    })

print("## Table 1: Source Size & LLM Token Efficiency (Exact Same Boards)")
print()
print("| Board | Stackup | Parts/Nets | `.trc` Bytes (Lines) | `.trc` ~Tok | KiCad `.kicad_pcb` | KiCad `.kicad_sch` | KiCad `.kicad_pro` | KiCad Total Bytes (Lines) | KiCad ~Tok | Ratio |")
print("|---|---|---|---:|---:|---:|---:|---:|---:|---:|---:|")
for row in results["size_comparison"]:
    print(
        f"| `{row['board']}` | {row['stackup']} | {row['parts']}/{row['nets']} "
        f"| {row['trc_bytes']:,} ({row['trc_lines']}) | {row['trc_tokens']:,} "
        f"| {row['kicad_pcb_bytes']:,} | {row['kicad_sch_bytes']:,} | {row['kicad_pro_bytes']:,} "
        f"| {row['kicad_total_bytes']:,} ({row['kicad_total_lines']:,}) | {row['kicad_total_tokens']:,} "
        f"| **{row['ratio']:.1f}×** |"
    )
print()

print("## Table 2: End-to-End Build Latency & Peak RSS")
print()
print("| Board | Stackup | `tracera eval` (ms) | Eval Min–Max (ms) | Eval Peak RSS | Full Fab+KiCad+PNG Bundle (ms) | Bundle Peak RSS | `tracera lint .kicad_pcb` (ms) |")
print("|---|---|---:|---:|---:|---:|---:|---:|")
for row in results["build_latency"]:
    print(
        f"| `{row['board']}` | {row['stackup']} "
        f"| **{row['eval_median_ms']:.1f}** | {row['eval_min_ms']:.1f}–{row['eval_max_ms']:.1f} "
        f"| {row['eval_rss_mib']:.1f} MiB "
        f"| **{row['bundle_median_ms']:.1f}** | {row['bundle_rss_mib']:.1f} MiB "
        f"| {row['lint_kicad_median_ms']:.1f} |"
    )
print()

# ---------------------------------------------------------------------------
# 3. Tier-2 Plugin Benchmarks (parts cold/warm/cache + export/dfm plugins)
# ---------------------------------------------------------------------------
if bun_path and PLUGIN_DIR.is_dir():
    plugin_bench_board = ROOT / "exercises/ex06_4l_mixed_signal.trc"
    p_out = TMP / "plugin_exports"
    p_out.mkdir(parents=True, exist_ok=True)

    # 3a. parts plugin: cold CLI one-shot vs MCP cold spawn vs warm persistent worker vs session cache hit
    parts_src = (
        'board(20, 15, rules="jlcpcb_2l")\n'
        'R1 = part("basic:res:0603:10k") | at(6, 7.5)\n'
        'C1 = part("basic:cap:0603:100nF") | at(14, 7.5)\n'
        'net("SIG", [R1.1, C1.1])\n'
        'net("GND", [R1.2, C1.2])\n'
        'autoroute()\n'
    ).encode()
    cold_oneshot = bench_cmd(
        [TRACERA, "eval", "--allow-plugins", "parts", "--plugin-dir", str(PLUGIN_DIR), "-"],
        runs=RUNS,
        warmup=0,
        stdin_bytes=parts_src,
    )

    # Persistent MCP session measuring:
    #   - Turn 1: cold spawn of persistent `parts` Bun worker + 1st RPC
    #   - Turns 2..N: warm persistent worker (distinct uncached URIs, zero spawn!)
    #   - Turns N+1..2N: session part_cache hits (repeat URI, zero IPC!)
    def mcp_call(proc, req_id, code):
        req = {
            "jsonrpc": "2.0",
            "id": req_id,
            "method": "tools/call",
            "params": {"name": "eval", "arguments": {"code": code}},
        }
        line = (json.dumps(req) + "\n").encode()
        t0 = time.perf_counter()
        proc.stdin.write(line)
        proc.stdin.flush()
        resp_line = proc.stdout.readline()
        dt_ms = (time.perf_counter() - t0) * 1000.0
        if not resp_line:
            err = proc.stderr.read().decode(errors="replace")
            raise RuntimeError(f"MCP closed unexpectedly: {err}")
        resp = json.loads(resp_line.decode())
        if "error" in resp or resp.get("result", {}).get("isError"):
            raise RuntimeError(f"MCP error: {resp}")
        return dt_ms

    mcp_proc = subprocess.Popen(
        [
            TRACERA, "mcp",
            "--root", str(TMP),
            "--allow-plugins", "parts,manufacturing,3d,advanced",
            "--plugin-dir", str(PLUGIN_DIR),
        ],
        stdin=subprocess.PIPE,
        stdout=subprocess.PIPE,
        stderr=subprocess.PIPE,
        cwd=str(ROOT),
    )
    try:
        # Initialize MCP handshake
        init_req = {"jsonrpc": "2.0", "id": 0, "method": "initialize", "params": {"protocolVersion": "2024-11-05"}}
        mcp_proc.stdin.write((json.dumps(init_req) + "\n").encode())
        mcp_proc.stdin.flush()
        _ = mcp_proc.stdout.readline()

        # Turn 1: create board + first part (cold spawn of persistent Bun worker)
        cold_mcp_spawn_ms = mcp_call(
            mcp_proc,
            1,
            'board(80, 40, rules="jlcpcb_2l")\nR1 = part("basic:res:0603:10k") | at(6, 10)\n',
        )

        # Turns 2..8: distinct uncached URIs -> warm persistent worker (zero process spawn)
        warm_uris = [
            "basic:res:0603:1k",
            "basic:res:0603:4.7k",
            "basic:res:0603:47k",
            "basic:res:0603:100k",
            "basic:res:0402:1k",
            "basic:res:0402:10k",
            "basic:cap:0603:100nF",
        ]
        warm_times = [
            mcp_call(mcp_proc, 10 + i, f'RW{i} = part("{u}") | at({12 + i * 6}, 10)\n')
            for i, u in enumerate(warm_uris)
        ]

        # Turns 9..15: repeat URI already in Session part_cache -> zero IPC
        cache_times = [
            mcp_call(mcp_proc, 30 + i, f'RC{i} = part("basic:res:0603:10k") | at({12 + i * 6}, 25)\n')
            for i in range(7)
        ]
    finally:
        try:
            mcp_proc.stdin.close()
        except Exception:
            pass
        mcp_proc.wait(timeout=5)

    # 3b. Official export & DFM plugins (CLI one-shot on exercises/ex06_4l_mixed_signal.trc)
    ex06_exports = [
        ("--export ibom", "manufacturing", "ibom", "board_ibom.html"),
        ("--export ipc356", "manufacturing", "ipc356", "board.ipc"),
        ("--export gltf-detailed", "3d", "gltf-detailed", "board_detailed.gltf"),
        ("--export step-detailed", "3d", "step-detailed", "board_detailed.step"),
        ("--export specctra-dsn", "advanced", "specctra-dsn", "board.dsn"),
    ]
    export_rows = []
    for label, pname, fmt, out_fname in ex06_exports:
        fdir = p_out / fmt
        fdir.mkdir(parents=True, exist_ok=True)
        st = bench_cmd(
            [
                TRACERA, "eval",
                "--allow-plugins", pname,
                "--plugin-dir", str(PLUGIN_DIR),
                "--export", f"{fmt}:{fdir}",
                str(plugin_bench_board),
            ],
            runs=RUNS,
            warmup=WARMUP,
        )
        out_file = fdir / out_fname
        out_bytes = out_file.stat().st_size if out_file.exists() else 0
        export_rows.append({
            "op": label,
            "plugin": pname,
            "median_ms": round(st["median_ms"], 1),
            "min_ms": round(st["min_ms"], 1),
            "max_ms": round(st["max_ms"], 1),
            "peak_rss_mib": round(st["peak_rss_mib"], 1),
            "output_file": out_fname,
            "output_bytes": out_bytes,
        })

    # Manufacturing DFM lint
    dfm_stat = bench_cmd(
        [
            TRACERA, "lint",
            "--allow-plugins", "manufacturing",
            "--plugin-dir", str(PLUGIN_DIR),
            str(plugin_bench_board),
        ],
        runs=RUNS,
        warmup=WARMUP,
    )
    export_rows.append({
        "op": "lint --allow-plugins manufacturing",
        "plugin": "manufacturing",
        "median_ms": round(dfm_stat["median_ms"], 1),
        "min_ms": round(dfm_stat["min_ms"], 1),
        "max_ms": round(dfm_stat["max_ms"], 1),
        "peak_rss_mib": round(dfm_stat["peak_rss_mib"], 1),
        "output_file": "(6 DFM rules)",
        "output_bytes": 0,
    })

    # Bonus: combined 5-export run in a single CLI invocation (shows persistent worker reuse for manufacturing & 3d)
    comb_dir = p_out / "combined"
    comb_dir.mkdir(parents=True, exist_ok=True)
    comb_stat = bench_cmd(
        [
            TRACERA, "eval",
            "--allow-plugins", "manufacturing,3d,advanced",
            "--plugin-dir", str(PLUGIN_DIR),
            "--export", f"ibom:{comb_dir}",
            "--export", f"ipc356:{comb_dir}",
            "--export", f"gltf-detailed:{comb_dir}",
            "--export", f"step-detailed:{comb_dir}",
            "--export", f"specctra-dsn:{comb_dir}",
            str(plugin_bench_board),
        ],
        runs=RUNS,
        warmup=WARMUP,
    )

    results["plugins"] = {
        "parts_cold_oneshot_cli_ms": round(cold_oneshot["median_ms"], 1),
        "parts_cold_oneshot_rss_mib": round(cold_oneshot["peak_rss_mib"], 1),
        "parts_mcp_cold_spawn_ms": round(cold_mcp_spawn_ms, 1),
        "parts_mcp_warm_worker_median_ms": round(statistics.median(warm_times), 2),
        "parts_mcp_warm_worker_min_ms": round(min(warm_times), 2),
        "parts_mcp_warm_worker_max_ms": round(max(warm_times), 2),
        "parts_mcp_session_cache_median_ms": round(statistics.median(cache_times), 2),
        "parts_mcp_session_cache_min_ms": round(min(cache_times), 2),
        "parts_mcp_session_cache_max_ms": round(max(cache_times), 2),
        "ex06_exports": export_rows,
        "ex06_all_5_exports_combined_ms": round(comb_stat["median_ms"], 1),
    }

    print("## Table 3: Tier-2 Plugin Timings")
    print()
    print("### 3A. `tracera-plugin-parts` Worker & Session Cache Lifecycle")
    print()
    print("| Mode | Description | Latency (ms) | Notes |")
    print("|---|---|---:|---|")
    print(f"| Cold one-shot CLI | `tracera eval --allow-plugins parts` (2 parts + route) | **{cold_oneshot['median_ms']:.1f}** | Spawns Bun + parses plugin per CLI invocation (Peak RSS {cold_oneshot['peak_rss_mib']:.1f} MiB) |")
    print(f"| MCP Turn 1 (cold spawn) | First `part(\"basic:...\")` in `tracera mcp` session | **{cold_mcp_spawn_ms:.1f}** | Spawns persistent Bun worker (`persistent: true`) |")
    print(f"| MCP Warm Worker | New uncached `basic:` URI via live stdio pipe | **{statistics.median(warm_times):.2f}** | Zero process spawn (range {min(warm_times):.2f}–{max(warm_times):.2f} ms across {len(warm_times)} URIs) |")
    print(f"| MCP Session Cache Hit | Repeat `basic:` URI from in-memory `part_cache` | **{statistics.median(cache_times):.2f}** | Zero IPC (range {min(cache_times):.2f}–{max(cache_times):.2f} ms across {len(cache_times)} turns) |")
    print()

    print("### 3B. Official Export & DFM Plugins on `exercises/ex06_4l_mixed_signal.trc` (4L, 28 parts, 19 nets)")
    print()
    print("| Command / Flag | Plugin | Median (ms) | Min–Max (ms) | Output Artifact |")
    print("|---|---|---:|---:|---|")
    for r in export_rows:
        art = f"`{r['output_file']}` ({r['output_bytes']:,} B)" if r["output_bytes"] else r["output_file"]
        print(f"| `{r['op']}` | `{r['plugin']}` | **{r['median_ms']:.1f}** | {r['min_ms']:.1f}–{r['max_ms']:.1f} | {art} |")
    print(f"| *All 5 exports in one `eval`* | `manufacturing,3d,advanced` | **{comb_stat['median_ms']:.1f}** | {comb_stat['min_ms']:.1f}–{comb_stat['max_ms']:.1f} | Reuses persistent `manufacturing` & `3d` workers |")
    print()
else:
    print("## Table 3: Tier-2 Plugin Timings")
    print()
    print("_Skipped: `bun` not found in PATH._")
    print()

# ---------------------------------------------------------------------------
# 4. Optional kicad-cli ERC & DRC on exact same exported boards
# ---------------------------------------------------------------------------
if kicad_mode:
    try:
        # Check whether --refill-zones is supported
        help_cmd = (
            ["kicad-cli", "pcb", "drc", "--help"]
            if kicad_mode == "local"
            else ["docker", "exec", docker_cid, "kicad-cli", "pcb", "drc", "--help"]
        )
        help_txt = subprocess.check_output(help_cmd, text=True, stderr=subprocess.STDOUT)
        refill_args = ["--refill-zones"] if "--refill-zones" in help_txt else []

        for rel_path, stackup, parts, nets in BOARDS:
            slug, kicad_pcb, kicad_sch, _ = exported_paths[rel_path]
            erc_json = kicad_sch.with_suffix(".erc.json")
            drc_json = kicad_pcb.with_suffix(".drc.json")

            if kicad_mode == "local":
                erc_cmd = [
                    "kicad-cli", "sch", "erc",
                    "--severity-error", "--exit-code-violations",
                    "--format", "json", "-o", str(erc_json), str(kicad_sch),
                ]
                drc_cmd = [
                    "kicad-cli", "pcb", "drc", *refill_args, "--schematic-parity",
                    "--severity-error", "--exit-code-violations",
                    "--format", "json", "-o", str(drc_json), str(kicad_pcb),
                ]
            else:
                rel_sch = f"/work/{kicad_sch.relative_to(TMP)}"
                rel_pcb = f"/work/{kicad_pcb.relative_to(TMP)}"
                rel_erc = f"/work/{erc_json.relative_to(TMP)}"
                rel_drc = f"/work/{drc_json.relative_to(TMP)}"
                erc_cmd = [
                    "docker", "exec", docker_cid,
                    "kicad-cli", "sch", "erc",
                    "--severity-error", "--exit-code-violations",
                    "--format", "json", "-o", rel_erc, rel_sch,
                ]
                drc_cmd = [
                    "docker", "exec", docker_cid,
                    "kicad-cli", "pcb", "drc", *refill_args, "--schematic-parity",
                    "--severity-error", "--exit-code-violations",
                    "--format", "json", "-o", rel_drc, rel_pcb,
                ]

            erc_st = bench_cmd(erc_cmd, runs=min(RUNS, 3), warmup=1)
            drc_st = bench_cmd(drc_cmd, runs=min(RUNS, 3), warmup=1)

            results["kicad_cli"].append({
                "board": rel_path,
                "stackup": stackup,
                "erc_median_ms": round(erc_st["median_ms"], 1),
                "drc_median_ms": round(drc_st["median_ms"], 1),
                "total_ms": round(erc_st["median_ms"] + drc_st["median_ms"], 1),
                "drc_rss_mib": round(drc_st["peak_rss_mib"], 1) if kicad_mode == "local" else None,
            })

        print(f"## Table 4: `kicad-cli {kicad_ver}` ERC & DRC on Exact Same Exported Boards ({kicad_mode})")
        print()
        print("| Board | Stackup | `kicad-cli sch erc` (ms) | `kicad-cli pcb drc --refill-zones --schematic-parity` (ms) | Combined ERC+DRC (ms) |")
        print("|---|---|---:|---:|---:|")
        for r in results["kicad_cli"]:
            print(f"| `{r['board']}` | {r['stackup']} | {r['erc_median_ms']:.1f} | {r['drc_median_ms']:.1f} | **{r['total_ms']:.1f}** |")
        print()
    finally:
        if docker_cid:
            subprocess.run(["docker", "rm", "-f", docker_cid], stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL)

if JSON_OUT:
    Path(JSON_OUT).write_text(json.dumps(results, indent=2) + "\n")
    print(f"_Wrote structured JSON results to `{JSON_OUT}`._")
PY
