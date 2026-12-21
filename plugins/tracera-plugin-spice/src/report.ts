/**
 * Human-readable `spice_report.md`, machine-readable `spice_report.json`, `drc/check` violations.
 */

import { CheckSummary, Finding, SpiceAnalysis, Status } from "./checks.ts";
import { sanitizeCommentLine } from "./models.ts";
import { eng } from "./values.ts";

export interface PluginViolation {
  severity: "error" | "warning";
  code: string;
  message: string;
  refdes?: string;
  net?: string;
  hint?: string;
}

const ICON: Record<Status, string> = { PASS: "PASS", WARN: "WARN", FAIL: "FAIL", SKIP: "SKIP", INFO: "info" };

/** `spice.power_stress` -> `spice:power_stress` (the host keeps codes already prefixed with the plugin name). */
export function hostCode(code: string): string {
  return code.replace(/^spice\./, "spice:");
}

export function violationsOf(a: SpiceAnalysis): PluginViolation[] {
  const out: PluginViolation[] = [];
  for (const c of a.checks) {
    for (const f of c.findings) {
      if (f.status !== "FAIL" && f.status !== "WARN") continue;
      const v: PluginViolation = { severity: f.status === "FAIL" ? "error" : "warning", code: hostCode(f.code), message: f.message };
      if (f.refdes) v.refdes = f.refdes;
      if (f.net) v.net = f.net;
      if (f.hint) v.hint = f.hint;
      out.push(v);
    }
  }
  const unk = a.circuit.unknownValues;
  if (unk.length) {
    const skipped = a.checks.flatMap((c) => c.findings.filter((f) => f.status === "SKIP" && /unknown value|values unknown/.test(f.message))).length;
    out.push({
      severity: "warning",
      code: "spice:value_unknown",
      message: `${unk.length} part(s) have no numeric electrical value and were left open in the simulation: ${unk
        .slice(0, 8)
        .map((u) => `${u.refdes} '${u.value}'`)
        .join(", ")}${unk.length > 8 ? ", ..." : ""}${skipped ? `; ${skipped} dependent check(s) skipped` : ""}`,
      hint: "put the electrical value in value(...) (e.g. value(\"31.6k\")) and keep role labels in a comment, or set mpn",
    });
  }
  const badOp = [a.nominal, ...a.reverse].filter((s) => !s.op.converged);
  const badTran = a.trans.filter((t) => !t.result.ok);
  if ((badOp.length || badTran.length) && !out.some((v) => v.code === "spice:convergence" && v.severity === "error")) {
    const parts: string[] = [];
    if (badOp.length) parts.push(`operating point did not converge for: ${badOp.map((s) => s.name).join(", ")}`);
    if (badTran.length) parts.push(`transient did not converge for: ${badTran.map((t) => t.label).join(", ")}`);
    out.push({
      severity: "error",
      code: "spice:convergence",
      message: `${parts.join("; ")}; dependent checks could not be verified`,
      hint: "check for conflicting voltage sources, shorted supply rails, or disconnected feedback networks",
    });
  }
  return out;
}

function mdEscape(s: string): string {
  return sanitizeCommentLine(s).replace(/\|/g, "\\|");
}

function findingRows(fs: Finding[]): string[] {
  const rows = ["| Status | Part / net | Result | Fix |", "|---|---|---|---|"];
  for (const f of fs) rows.push(`| ${ICON[f.status]} | ${mdEscape(f.refdes ?? f.net ?? "")} | ${mdEscape(f.message)} | ${mdEscape(f.hint ?? "")} |`);
  return rows;
}

export function renderMarkdown(a: SpiceAnalysis, boardName = "board"): string {
  const L: string[] = [];
  const c = a.circuit;
  L.push(`# SPICE physics verification — ${sanitizeCommentLine(boardName)}`);
  L.push("");
  L.push(`- **Backend:** ${sanitizeCommentLine(a.backend.reason)}`);
  const conv = [a.nominal, ...a.reverse].map((s) => `${sanitizeCommentLine(s.name)}: ${s.op.converged ? `converged (${sanitizeCommentLine(s.op.backend)}${s.op.iterations ? `, ${s.op.iterations} Newton iterations` : ""}${s.op.notes.length ? `, ${sanitizeCommentLine(s.op.notes.join("; "))}` : ""})` : `**did not converge** (${sanitizeCommentLine(s.op.notes.join("; "))})`}`);
  L.push(`- **Operating points:** ${conv.join(" · ")}`);
  L.push(`- **Transient analyses:** ${a.trans.length} (${sanitizeCommentLine([...new Set(a.trans.map((t) => t.result.backend))].join(", ") || "none")})`);
  L.push(`- **Circuit:** ${c.nodes.length} nodes, ${c.elements.length} elements; ngspice deck in \`spice_netlist.cir\``);
  if (c.panelInfo) {
    L.push(`- **Panel:** Panelized board detected (${c.panelInfo.cols}x${c.panelInfo.rows} tiles); simulating canonical tile ${sanitizeCommentLine(c.panelInfo.canonicalTile)}`);
  }
  L.push("");
  L.push("## Summary");
  L.push("");
  L.push("| # | Check | Result | Errors | Warnings |");
  L.push("|---|---|---|---|---|");
  for (const k of a.checks) {
    const e = k.findings.filter((f) => f.status === "FAIL").length;
    const w = k.findings.filter((f) => f.status === "WARN").length;
    L.push(`| ${k.id} | ${mdEscape(k.title)} | **${k.status}** | ${e} | ${w} |`);
  }
  L.push("");
  L.push("## Model assumptions");
  L.push("");
  for (const s of c.assumptions) L.push(`- ${sanitizeCommentLine(s)}`);
  if (c.unknownValues.length) {
    L.push(`- **Unknown values (left open):** ${c.unknownValues.map((u) => sanitizeCommentLine(`${u.refdes} '${u.value}' (${u.role})`)).join(", ")}. Checks that depend on them are SKIPPED, not guessed.`);
  }
  if (c.notModeled.length) L.push(`- **Not modeled:** ${c.notModeled.map((n) => sanitizeCommentLine(`${n.refdes} (${n.reason})`)).join(", ")}`);
  L.push("- Connectors, switches, crystals and ICs without a behavioral model are open circuits; capacitors are open at DC.");
  L.push("");
  L.push("### Device models");
  L.push("");
  L.push("| Part | Role | Model |");
  L.push("|---|---|---|");
  for (const p of [...c.parts.values()].sort((x, y) => x.refdes.localeCompare(y.refdes, "en", { numeric: true }))) {
    if (p.role === "capacitor") continue;
    L.push(`| ${mdEscape(p.refdes)} | ${mdEscape(p.role)} | ${mdEscape(p.label)} |`);
  }
  L.push("");
  L.push("## Operating point (nominal)");
  L.push("");
  const revHdr = a.reverse.map((r) => ` ${mdEscape(r.name)} |`).join("");
  L.push(`| Net | Nominal |${revHdr} Role |`);
  L.push(`|---|---|${a.reverse.map(() => "---|").join("")}---|`);
  for (const r of a.rails) {
    const node = c.netToNode.get(r.net) ?? "";
    const rev = a.reverse.map((s) => ` ${(s.op.v.get(node) ?? 0).toFixed(3)} V |`).join("");
    L.push(`| ${mdEscape(r.net)} | ${r.volts.toFixed(3)} V |${rev} ${mdEscape(r.role)} |`);
  }
  for (const s of c.sources) {
    const o = a.nominal.ops.get(s.name);
    if (o) L.push(`\nInput ${sanitizeCommentLine(s.net)}: ${s.volts} V, ${eng(o.i, "A")} (${eng(o.p, "W")}).`);
  }
  L.push("");
  for (const k of a.checks) L.push(...renderCheck(k));
  if (a.trans.length) {
    L.push("## Transient analyses");
    L.push("");
    L.push("| Analysis | Net | Backend | t_stop | V(final) |");
    L.push("|---|---|---|---|---|");
    for (const t of a.trans) {
      const node = c.netToNode.get(t.net) ?? "";
      const w = t.result.v.get(node) ?? [];
      L.push(`| ${mdEscape(t.label)} | ${mdEscape(t.net)} | ${mdEscape(t.result.backend)}${t.result.ok ? "" : " (failed)"} | ${eng(t.result.t[t.result.t.length - 1] ?? 0, "s")} | ${(w[w.length - 1] ?? 0).toFixed(3)} V |`);
    }
    L.push("");
  }
  L.push("---");
  L.push("Generated by `tracera-plugin-spice` (deterministic: identical board -> identical report).");
  return L.join("\n") + "\n";
}

function renderCheck(k: CheckSummary): string[] {
  const L = [`## Check ${k.id}: ${sanitizeCommentLine(k.title)} — ${k.status}`, ""];
  if (k.findings.length === 0) L.push("_Nothing to check._");
  else L.push(...findingRows(k.findings));
  L.push("");
  return L;
}

export function renderJson(a: SpiceAnalysis): string {
  const c = a.circuit;
  const opObj = (s: SpiceAnalysis["nominal"]) => ({
    name: s.name,
    converged: s.op.converged,
    backend: s.op.backend,
    notes: s.op.notes,
    nodes: Object.fromEntries([...s.op.v.entries()].filter(([n]) => n !== "0").sort().map(([n, v]) => [c.nodeToNet.get(n) ?? n, round(v)])),
    elements: Object.fromEntries(
      [...s.ops.values()]
        .sort((x, y) => (x.name < y.name ? -1 : 1))
        .map((o) => [o.name, { ref: o.ref ?? null, kind: o.kind, i: round(o.i), v: round(o.v), p: round(o.p), ...(o.vgs !== undefined ? { vgs: round(o.vgs) } : {}) }]),
    ),
  });
  const doc = {
    schema: "tracera.spice_report.v1",
    backend: { kind: a.backend.kind, reason: a.backend.reason },
    ...(c.panelInfo ? { panel: c.panelInfo } : {}),
    summary: Object.fromEntries(a.checks.map((k) => [`check${k.id}`, k.status])),
    checks: a.checks.map((k) => ({ id: k.id, title: k.title, status: k.status, findings: k.findings })),
    sources: c.sources,
    regulators: c.regulators,
    assumptions: c.assumptions,
    unknown_values: c.unknownValues,
    not_modeled: c.notModeled,
    rails: a.rails.map((r) => ({ ...r, volts: round(r.volts) })),
    operating_points: [opObj(a.nominal), ...a.reverse.map(opObj)],
    transients: a.trans.map((t) => ({ label: t.label, net: t.net, backend: t.result.backend, ok: t.result.ok, points: t.result.t.length, t_stop: t.result.t[t.result.t.length - 1] ?? 0 })),
    violations: violationsOf(a),
  };
  return JSON.stringify(doc, null, 2) + "\n";
}

function round(v: number): number {
  return Number.isFinite(v) ? Number(v.toPrecision(6)) : 0;
}

export function renderDecks(a: SpiceAnalysis): string {
  return a.decks.map((d) => `* ==== ${sanitizeCommentLine(d.name)} ====\n${d.deck}`).join("\n");
}
