#!/usr/bin/env bash
# End-to-end fab, determinism, Gerber X2, Excellon, and KiCad 8.0 verification suite
# for all reference examples/ and exercises/ boards in Tracera.
set -euo pipefail

SCRIPT_DIR="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
REPO_ROOT="$(cd "$SCRIPT_DIR/.." && pwd)"
DEFAULT_TRACERA_BIN="$REPO_ROOT/target/release/tracera"
TRACERA_BIN="${TRACERA_BIN:-$DEFAULT_TRACERA_BIN}"
EXPORT_KICAD_DIR=""
USER_BOARDS=()

while [[ $# -gt 0 ]]; do
  case "$1" in
    --export-kicad-dir)
      if [[ $# -lt 2 ]]; then
        echo "ERROR: --export-kicad-dir requires a directory argument" >&2
        exit 2
      fi
      EXPORT_KICAD_DIR="$2"
      shift 2
      ;;
    -h|--help)
      echo "Usage: $0 [--export-kicad-dir <dir>] [board.trc ...]"
      exit 0
      ;;
    -*)
      echo "ERROR: unknown argument: $1" >&2
      exit 2
      ;;
    *)
      USER_BOARDS+=("$1")
      shift
      ;;
  esac
done

if ! command -v python3 >/dev/null 2>&1; then
  echo "ERROR: python3 is required for verify_fab.sh" >&2
  exit 1
fi

if [[ ! -x "$TRACERA_BIN" ]]; then
  if [[ "$TRACERA_BIN" == "$DEFAULT_TRACERA_BIN" ]]; then
    echo "[verify_fab] Release binary missing at $TRACERA_BIN — building with cargo build --release..."
    (cd "$REPO_ROOT" && cargo build --release)
  else
    echo "ERROR: custom TRACERA_BIN is missing or not executable: $TRACERA_BIN" >&2
    exit 1
  fi
fi

if [[ -n "$EXPORT_KICAD_DIR" ]]; then
  mkdir -p "$EXPORT_KICAD_DIR"
fi

WORK_DIR="$(mktemp -d)"
trap 'rm -rf "$WORK_DIR"' EXIT

HAS_KICAD_CLI=0
if command -v kicad-cli >/dev/null 2>&1; then
  HAS_KICAD_CLI=1
fi

HAS_GERBV=0
if command -v gerbv >/dev/null 2>&1; then
  HAS_GERBV=1
fi

echo "[verify_fab] Binary:    $TRACERA_BIN"
echo "[verify_fab] kicad-cli: $([[ $HAS_KICAD_CLI -eq 1 ]] && echo "enabled ($(kicad-cli --version 2>/dev/null || echo detected))" || echo "not installed (skipped)")"
echo "[verify_fab] gerbv:     $([[ $HAS_GERBV -eq 1 ]] && echo "enabled" || echo "not installed (skipped)")"

# Collect .trc boards (explicit positional args or all examples/ and exercises/ sorted deterministically).
BOARDS=()
if [[ ${#USER_BOARDS[@]} -gt 0 ]]; then
  for b in "${USER_BOARDS[@]}"; do
    if [[ "$b" = /* ]]; then
      BOARDS+=("$b")
    elif [[ -f "$b" ]]; then
      BOARDS+=("$(cd "$(dirname "$b")" && pwd)/$(basename "$b")")
    else
      BOARDS+=("$REPO_ROOT/$b")
    fi
  done
else
  while IFS= read -r f; do
    BOARDS+=("$f")
  done < <(LC_ALL=C find "$REPO_ROOT/examples" "$REPO_ROOT/exercises" -maxdepth 1 -type f -name '*.trc' | LC_ALL=C sort)
fi

if [[ ${#BOARDS[@]} -eq 0 ]]; then
  echo "ERROR: no .trc boards found in examples/ or exercises/" >&2
  exit 1
fi

echo "[verify_fab] Verifying ${#BOARDS[@]} board(s)..."

for trc in "${BOARDS[@]}"; do
  rel="${trc#"$REPO_ROOT"/}"
  name="$(basename "$trc" .trc)"
  slug="${rel%.trc}"
  slug="${slug#/}"
  slug="${slug//\//__}"
  slug="${slug//[^A-Za-z0-9._-]/_}"
  run1="$WORK_DIR/${slug}_run1"
  run2="$WORK_DIR/${slug}_run2"
  mkdir -p "$run1" "$run2"

  # Run 1: strict eval + full fab/KiCad/schematic/SPICE/assembly exports
  set +e
  out1="$("$TRACERA_BIN" eval --strict \
    --out "$run1/${name}.zip" \
    --kicad "$run1/${name}.kicad_pcb" \
    --kicad-sch "$run1/${name}.kicad_sch" \
    --spice "$run1/${name}.cir" \
    --schematic "$run1/${name}.sch.svg" \
    --bom "$run1/bom.csv" \
    --cpl "$run1/cpl.csv" \
    "$trc" 2>&1)"
  rc1=$?
  set -e

  if [[ $rc1 -ne 0 ]] || [[ "$out1" != *"OK |"* ]] || [[ "$out1" != *"ERC=0 DRC=0 UNROUTED=0"* ]]; then
    echo "FAIL [$rel]: strict eval failed (exit=$rc1)" >&2
    echo "  output: $out1" >&2
    exit 1
  fi

  # Run 2: independent second invocation for byte-for-byte determinism check
  set +e
  out2="$("$TRACERA_BIN" eval --strict \
    --out "$run2/${name}.zip" \
    --kicad "$run2/${name}.kicad_pcb" \
    --kicad-sch "$run2/${name}.kicad_sch" \
    --spice "$run2/${name}.cir" \
    --schematic "$run2/${name}.sch.svg" \
    --bom "$run2/bom.csv" \
    --cpl "$run2/cpl.csv" \
    "$trc" 2>&1)"
  rc2=$?
  set -e

  if [[ $rc2 -ne 0 ]] || [[ "$out2" != *"OK |"* ]] || [[ "$out2" != *"ERC=0 DRC=0 UNROUTED=0"* ]]; then
    echo "FAIL [$rel]: second strict eval run failed (exit=$rc2)" >&2
    echo "  output: $out2" >&2
    exit 1
  fi

  # Embedded Python auditor: determinism, Gerber X2, Excellon, KiCad 8.0 (.kicad_pcb + .kicad_pro + .kicad_sch), SPICE, schematic SVG
  python3 - "$name" "$rel" "$run1" "$run2" <<'PY'
import hashlib
import json
import os
import re
import sys
import zipfile

name, rel, run1, run2 = sys.argv[1:5]
errors = []

def sha256_file(path: str) -> str:
    h = hashlib.sha256()
    with open(path, "rb") as f:
        for chunk in iter(lambda: f.read(65536), b""):
            h.update(chunk)
    return h.hexdigest()

def check_balanced_sexpr(txt: str, label: str) -> None:
    depth = 0
    in_str = False
    esc = False
    for pos, ch in enumerate(txt):
        if in_str:
            if esc:
                esc = False
            elif ch == "\\":
                esc = True
            elif ch == '"':
                in_str = False
        else:
            if ch == '"':
                in_str = True
            elif ch == "(":
                depth += 1
            elif ch == ")":
                depth -= 1
                if depth < 0:
                    errors.append(f"{label} unbalanced ')' at byte offset {pos}")
                    break
    if in_str:
        errors.append(f"{label} has unclosed string literal")
    if depth != 0:
        errors.append(f"{label} unbalanced parentheses (final depth={depth})")

# 1. Byte-for-byte determinism across all 8 exported artifacts
det_files = [
    f"{name}.zip",
    f"{name}.kicad_pcb",
    f"{name}.kicad_pro",
    f"{name}.kicad_sch",
    f"{name}.cir",
    f"{name}.sch.svg",
    "bom.csv",
    "cpl.csv",
]
zip_hash = ""
for fname in det_files:
    p1 = os.path.join(run1, fname)
    p2 = os.path.join(run2, fname)
    if not os.path.isfile(p1):
        errors.append(f"missing artifact in run1: {fname}")
        continue
    if not os.path.isfile(p2):
        errors.append(f"missing artifact in run2: {fname}")
        continue
    h1 = sha256_file(p1)
    h2 = sha256_file(p2)
    if h1 != h2:
        errors.append(f"non-deterministic {fname}: run1={h1} != run2={h2}")
    if fname == f"{name}.zip":
        zip_hash = h1[:12]

# 2. Gerber X2 + Excellon audit inside .zip
zip_path = os.path.join(run1, f"{name}.zip")
if os.path.isfile(zip_path):
    with zipfile.ZipFile(zip_path, "r") as zf:
        names = zf.namelist()
        expected_gerber_exts = (".GTL", ".GBL", ".GTS", ".GBS", ".GTO", ".GBO", ".GTP", ".GBP", ".GKO")
        for ext in expected_gerber_exts:
            if not any(n.endswith(ext) for n in names):
                errors.append(f"zip missing required Gerber layer {ext}")
        if not any(n.endswith("-PTH.drl") for n in names):
            errors.append("zip missing required -PTH.drl")

        is_4l_zip = any(n.endswith(".G1L") for n in names) or any(n.endswith(".G2L") for n in names)
        if is_4l_zip:
            for ext in (".G1L", ".G2L"):
                if not any(n.endswith(ext) for n in names):
                    errors.append(f"4L zip missing inner copper layer {ext}")

        gerber_files = [n for n in names if not n.endswith(".drl")]
        drl_files = [n for n in names if n.endswith(".drl")]

        aper_func_seen = False
        for gname in gerber_files:
            txt = zf.read(gname).decode("utf-8")
            lines = [ln.strip() for ln in txt.splitlines()]

            # Mandatory G01* linear interpolation mode & M02* EOF
            if "G01*" not in lines:
                errors.append(f"{gname}: missing mandatory G01*")
            if "M02*" not in lines:
                errors.append(f"{gname}: missing mandatory M02*")

            # 4L vs 2L Gerber X2 FileFunction checks (prevent L2,Bot colliding with In1 L2,Inr!)
            if gname.endswith(".G1L") and "%TF.FileFunction,Copper,L2,Inr*%" not in txt:
                errors.append(f"{gname}: missing %TF.FileFunction,Copper,L2,Inr*%")
            if gname.endswith(".G2L") and "%TF.FileFunction,Copper,L3,Inr*%" not in txt:
                errors.append(f"{gname}: missing %TF.FileFunction,Copper,L3,Inr*%")
            if gname.endswith(".GBL"):
                exp_bot = "%TF.FileFunction,Copper,L4,Bot*%" if is_4l_zip else "%TF.FileFunction,Copper,L2,Bot*%"
                if exp_bot not in txt:
                    errors.append(f"{gname}: missing {exp_bot}")

            # Soldermask negative polarity
            if gname.endswith(".GTS") or gname.endswith(".GBS"):
                if "%TF.FilePolarity,Negative*%" not in txt:
                    errors.append(f"{gname}: missing %TF.FilePolarity,Negative*%")

            # Profile (.GKO) must omit FilePolarity
            if gname.endswith(".GKO"):
                if "%TF.FilePolarity" in txt:
                    errors.append(f"{gname}: forbidden %TF.FilePolarity present on outline/profile layer")

            # %TA.AperFunction presence
            if "%TA.AperFunction" in txt:
                aper_func_seen = True
            if gname.endswith((".GTL", ".GBL", ".GTS", ".GBS", ".GKO")):
                if "%TA.AperFunction" not in txt:
                    errors.append(f"{gname}: missing %TA.AperFunction")

            # Audit all %AM...% aperture macro blocks
            for am_match in re.finditer(r"%AM([^%]+)%", txt, flags=re.S):
                am_body = am_match.group(1)
                if "-$" in am_body:
                    errors.append(f"{gname}: forbidden legacy unary minus '-$' in %AM macro")
                if re.search(r"\$\d+", am_body):
                    errors.append(f"{gname}: forbidden legacy '$' macro variable in %AM macro")
                # Check primitive statements (split by '*')
                stmts = [s.strip() for s in am_body.split("*") if s.strip()]
                # stmts[0] is macro name; remaining are primitives
                for stmt in stmts[1:]:
                    if stmt.startswith("0 "):
                        continue  # comment primitive
                    parts = [p.strip() for p in stmt.split(",")]
                    if parts and parts[0] == "1":
                        # Circle primitive 1: 4 params = 5 comma-separated tokens (1,exp,dia,cx,cy)
                        # 5 params = 6 tokens (rotated Circle Prim 1 — broken in gerbv < 2.12!)
                        if len(parts) != 5:
                            errors.append(
                                f"{gname}: Circle Prim 1 has {len(parts)-1} params (expected 4, never 5-param rotated): {stmt}"
                            )

        if not aper_func_seen:
            errors.append("no %TA.AperFunction found in Gerber set")

        # Excellon audit
        for dname in drl_files:
            txt = zf.read(dname).decode("utf-8")
            lines = [ln.strip() for ln in txt.splitlines() if ln.strip()]
            if ";FILE_FORMAT=3:3" not in lines:
                errors.append(f"{dname}: missing ;FILE_FORMAT=3:3")
            if "M30" not in lines:
                errors.append(f"{dname}: missing M30")

            # Every G85 slot line must be immediately followed by G05
            for idx, ln in enumerate(lines):
                if "G85" in ln:
                    if idx + 1 >= len(lines) or lines[idx + 1] != "G05":
                        nxt = lines[idx + 1] if idx + 1 < len(lines) else "<EOF>"
                        errors.append(f"{dname}: G85 at line {idx+1} not followed by G05 (got {nxt!r})")

            # If -NPTH.drl is present, it must NOT be empty (must define a tool & at least one hit)
            if dname.endswith("-NPTH.drl"):
                has_tool = any(re.match(r"^T\d+C", ln) for ln in lines)
                has_hit = any(re.match(r"^X[-0-9.]+Y[-0-9.]+", ln) for ln in lines)
                if not (has_tool and has_hit):
                    errors.append(f"{dname}: empty -NPTH.drl must be omitted when no NPTH drills exist")

# 3. KiCad 8.0 (.kicad_pcb + .kicad_pro + .kicad_sch), SPICE (.cir), and schematic SVG audit
pcb_path = os.path.join(run1, f"{name}.kicad_pcb")
pro_path = os.path.join(run1, f"{name}.kicad_pro")
sch_path = os.path.join(run1, f"{name}.kicad_sch")
cir_path = os.path.join(run1, f"{name}.cir")
svg_path = os.path.join(run1, f"{name}.sch.svg")

if os.path.isfile(pcb_path):
    pcb = open(pcb_path, "r", encoding="utf-8").read()
    if "(version 20240108)" not in pcb:
        errors.append(".kicad_pcb missing KiCad 8.0 (version 20240108)")

    check_balanced_sexpr(pcb, ".kicad_pcb")

    if "(island_removal_mode 1)" in pcb:
        errors.append(".kicad_pcb contains forbidden (island_removal_mode 1)")
    if "(zone" in pcb and "(island_removal_mode 0)" not in pcb:
        errors.append(".kicad_pcb has zones but is missing (island_removal_mode 0)")
    if "(curved_edges" in pcb:
        errors.append(".kicad_pcb contains forbidden KiCad 8 parse-error token (curved_edges ...)")
    if "(tenting" in pcb:
        errors.append(".kicad_pcb contains forbidden KiCad 9 token (tenting ...)")
    if "F.CrtYd" not in pcb:
        errors.append(".kicad_pcb missing F.CrtYd courtyard layer")

if os.path.isfile(pro_path):
    try:
        pro = json.loads(open(pro_path, "r", encoding="utf-8").read())
        meta_ver = pro.get("net_settings", {}).get("meta", {}).get("version")
        if meta_ver != 3:
            errors.append(f".kicad_pro net_settings.meta.version == {meta_ver!r} (expected 3)")
    except Exception as exc:
        errors.append(f".kicad_pro invalid JSON: {exc}")

if os.path.isfile(sch_path):
    sch = open(sch_path, "r", encoding="utf-8").read()
    if not sch.lstrip().startswith("(kicad_sch"):
        errors.append(".kicad_sch missing (kicad_sch header")
    if "(version 20231120)" not in sch:
        errors.append(".kicad_sch missing KiCad 8.0 (version 20231120)")
    check_balanced_sexpr(sch, ".kicad_sch")

if os.path.isfile(cir_path):
    cir = open(cir_path, "r", encoding="utf-8").read()
    cir_lines = [ln.strip() for ln in cir.splitlines() if ln.strip()]
    if not cir_lines or not cir_lines[0].startswith("* Tracera SPICE3 Netlist:"):
        errors.append(".cir missing '* Tracera SPICE3 Netlist:' title line")
    if not cir_lines or cir_lines[-1] != ".end":
        errors.append(".cir missing final '.end' card")

if os.path.isfile(svg_path):
    svg = open(svg_path, "r", encoding="utf-8").read()
    if not svg.lstrip().startswith("<svg ") or "</svg>" not in svg:
        errors.append(".sch.svg is not a valid SVG document")

if errors:
    print(f"FAIL [{rel}]:", file=sys.stderr)
    for e in errors:
        print(f"  - {e}", file=sys.stderr)
    sys.exit(1)

print(f"  PASS [{rel}] sha256(zip)={zip_hash} | det=OK gerberX2=OK excellon=OK kicad8=OK sch=OK spice=OK")
PY

  # Optional: export verified KiCad files for downstream CI jobs (e.g. kicad/kicad:8.0 container)
  if [[ -n "$EXPORT_KICAD_DIR" ]]; then
    cp "$run1/${name}.kicad_pcb" "$EXPORT_KICAD_DIR/${slug}.kicad_pcb"
    cp "$run1/${name}.kicad_pro" "$EXPORT_KICAD_DIR/${slug}.kicad_pro"
    cp "$run1/${name}.kicad_sch" "$EXPORT_KICAD_DIR/${slug}.kicad_sch"
  fi

  # Optional external tool 1: kicad-cli ERC & DRC with zone refill (KiCad 8.0 / 8.0.x / 9.0)
  if [[ $HAS_KICAD_CLI -eq 1 ]]; then
    erc_rpt="$WORK_DIR/${slug}.erc.json"
    if ! kicad-cli sch erc --severity-error --exit-code-violations --format json -o "$erc_rpt" "$run1/${name}.kicad_sch"; then
      echo "FAIL [$rel]: kicad-cli sch erc reported errors:" >&2
      [[ -f "$erc_rpt" ]] && cat "$erc_rpt" >&2
      exit 1
    fi
    echo "    kicad-cli ERC: PASS"

    drc_rpt="$WORK_DIR/${slug}.drc.rpt"
    refill_args=()
    if kicad-cli pcb drc --help 2>&1 | grep -q -- "--refill-zones"; then
      refill_args=(--refill-zones)
    elif command -v python3 >/dev/null 2>&1; then
      python3 -c 'import sys, pcbnew; b = pcbnew.LoadBoard(sys.argv[1]); pcbnew.ZONE_FILLER(b).Fill(b.Zones()); b.Save(sys.argv[1])' "$run1/${name}.kicad_pcb" 2>/dev/null || true
    fi
    if ! kicad-cli pcb drc "${refill_args[@]}" --severity-error --exit-code-violations --output "$drc_rpt" "$run1/${name}.kicad_pcb"; then
      echo "FAIL [$rel]: kicad-cli pcb drc reported errors:" >&2
      [[ -f "$drc_rpt" ]] && cat "$drc_rpt" >&2
      exit 1
    fi
    echo "    kicad-cli DRC: PASS"
  fi

  # Optional external tool 2: gerbv parse & SVG export check
  if [[ $HAS_GERBV -eq 1 ]]; then
    gdir="$WORK_DIR/gerbv_${slug}"
    mkdir -p "$gdir"
    python3 -c 'import sys, zipfile; zipfile.ZipFile(sys.argv[1]).extractall(sys.argv[2])' "$run1/${name}.zip" "$gdir"
    gsvg="$WORK_DIR/${slug}.gerbv.svg"
    if ! gerbv --export=svg --output="$gsvg" "$gdir"/* >/dev/null 2>"$WORK_DIR/${slug}.gerbv.err"; then
      echo "FAIL [$rel]: gerbv parse check failed:" >&2
      cat "$WORK_DIR/${slug}.gerbv.err" >&2
      exit 1
    fi
    if [[ ! -s "$gsvg" ]]; then
      echo "FAIL [$rel]: gerbv produced empty SVG output" >&2
      exit 1
    fi
    echo "    gerbv parse:   PASS"
  fi
done

# 4. Dedicated Excellon probe: verify empty -NPTH.drl is omitted when no NPTH drills exist
NO_NPTH_TRC="$WORK_DIR/no_npth_probe.trc"
cat > "$NO_NPTH_TRC" <<'TRC'
board(18, 12) | corner_radius(1.0)
R1 = res("0603", "10k") | lcsc("C25804") | at(6.0, 6.0)
R2 = res("0603", "10k") | lcsc("C25804") | at(12.0, 6.0)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="bottom")
autoroute()
TRC

"$TRACERA_BIN" eval --strict --out "$WORK_DIR/no_npth_probe.zip" "$NO_NPTH_TRC" >/dev/null
python3 - "$WORK_DIR/no_npth_probe.zip" <<'PY'
import sys, zipfile
names = zipfile.ZipFile(sys.argv[1], "r").namelist()
if any(n.endswith("-NPTH.drl") for n in names):
    print(f"FAIL [no_npth_probe]: empty -NPTH.drl was NOT omitted: {names}", file=sys.stderr)
    sys.exit(1)
if not any(n.endswith("-PTH.drl") for n in names):
    print(f"FAIL [no_npth_probe]: -PTH.drl missing: {names}", file=sys.stderr)
    sys.exit(1)
print("  PASS [no_npth_probe] empty -NPTH.drl omitted cleanly when zero NPTH drills exist")
PY

echo "[verify_fab] ALL ${#BOARDS[@]} boards + no-NPTH probe PASSED 100%."
