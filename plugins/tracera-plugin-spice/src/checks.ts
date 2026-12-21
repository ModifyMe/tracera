/**
 * The four automated physics checks:
 *   1. Power stress: resistor I²R vs package rating (0402 63 / 0603 100 / 0805 125 / 1206 250 / 2512 1000 mW;
 *      warn > 80 %, error > 100 %), LED current window (0.5 .. 25 mA), diode / Zener / MOSFET / LDO
 *      dissipation and short-circuit currents.
 *   2. Rail regulation: buck / LDO output (from the real FB divider) vs the rail name (±5 %), dropout / UVLO.
 *   3. Reverse polarity: each non-keyed input reversed (others off); protected rails must stay above -0.5 V,
 *      |Vgs| <= Vgs(max) for every MOSFET in every scenario.
 *   4. Timing: EN / NRST RC release delay (.tran, t to 0.7 Vrail in 100 µs .. 1 s) and MOSFET gate drive
 *      (.tran on the R·Ciss network: final Vgs vs Rds(on)-rated Vgs, 10-90 % rise <= 1 µs).
 */

import { BoardIr, normalizePanelBoard } from "./ir.ts";
import {
  BuildOptions,
  buildCircuit,
  Circuit,
  Element,
  fmtR,
  isGroundNet,
  isIsolatedGroundNet,
  MosModel,
  sanitizeCommentLine,
} from "./models.ts";
import { Backend, chooseBackend, ElementOp, elementOps, OpPoint, operatingPoint, Scenario, transient, TranResult } from "./solver.ts";
import { eng } from "./values.ts";

export type Status = "PASS" | "WARN" | "FAIL" | "SKIP" | "INFO";

export interface Finding {
  check: 1 | 2 | 3 | 4;
  status: Status;
  code: string;
  message: string;
  refdes?: string;
  net?: string;
  hint?: string;
}

export interface CheckSummary {
  id: 1 | 2 | 3 | 4;
  title: string;
  status: Status;
  findings: Finding[];
}

export interface RailRow {
  net: string;
  volts: number;
  role: string;
}

export interface ScenarioResult {
  name: string;
  op: OpPoint;
  ops: Map<string, ElementOp>;
}

export interface TranRecord {
  label: string;
  refdes: string;
  net: string;
  result: TranResult;
}

export interface SpiceAnalysis {
  backend: Backend;
  circuit: Circuit;
  nominal: ScenarioResult;
  reverse: ScenarioResult[];
  trans: TranRecord[];
  rails: RailRow[];
  checks: CheckSummary[];
  /** Concatenated decks of every analysis that ran (nominal first). */
  decks: { name: string; deck: string }[];
}

export interface AnalyzeOptions extends BuildOptions {
  backend?: string;
  env?: Record<string, string | undefined>;
}

const RANK: Record<Status, number> = { FAIL: 4, WARN: 3, PASS: 2, INFO: 1, SKIP: 0 };
function worst(findings: Finding[]): Status {
  let s: Status = "SKIP";
  for (const f of findings) if (RANK[f.status] > RANK[s]) s = f.status;
  return s;
}

const mA = (a: number) => eng(a, "A");
const mW = (w: number) => eng(w, "W");
const V = (v: number) => `${v.toFixed(v !== 0 && Math.abs(v) < 1 ? 3 : 2)} V`;

const EN_PIN = /^(EN|CHIP_EN|CHIP_PU|NRST|RST|N?RESET|RESET_N|RUN|XRES|MCLR)$/i;

const LDO_PKG_W: [RegExp, number][] = [
  [/TO-?263|D2PAK/i, 2.5],
  [/TO-?252|DPAK/i, 1.5],
  [/TO-?220/i, 2.0],
  [/SOT-?223/i, 1.0],
  [/SOT-?89/i, 0.6],
  [/SOT-?23|SC-?70|TSOT/i, 0.4],
  [/DFN|SON|QFN/i, 0.8],
  [/SOIC|SO-?8/i, 0.8],
];

export async function analyzeBoard(rawBoard: BoardIr, opts: AnalyzeOptions = {}): Promise<SpiceAnalysis> {
  const { board } = normalizePanelBoard(rawBoard);
  const circ = buildCircuit(rawBoard, opts);
  const backend = chooseBackend(opts.backend, opts.env);
  const decks: SpiceAnalysis["decks"] = [];
  const compByRef = new Map(board.components.map((c) => [c.refdes, c]));

  const isAnyGround = (net: string) => isGroundNet(net) || isIsolatedGroundNet(net);

  // Nets whose simulation is compromised by parts left open (unknown values)
  const tainted = new Map<string, string[]>();
  for (const u of circ.unknownValues) {
    const c = compByRef.get(u.refdes);
    for (const p of c?.pads ?? []) if (p.net && !isAnyGround(p.net)) tainted.set(p.net, [...(tainted.get(p.net) ?? []), `${u.refdes} '${u.value}'`]);
  }
  const taintOf = (...nets: (string | null | undefined)[]): string | null => {
    const hits = new Set<string>();
    for (const n of nets) if (n) for (const t of tainted.get(n) ?? []) hits.add(t);
    return hits.size ? [...hits].join(", ") : null;
  };

  // ---- Power-domain connected components (excluding global node "0")
  // Galvanically isolated domains (e.g. HV_LINE/HV_GND vs USB VBUS/GND -> AP2112K -> 3V3) do not share
  // non-ground circuit elements, so each domain keeps its own primary source active during nominal `.op`.
  const domAdj = new Map<string, string[]>();
  const linkDom = (a: string | null | undefined, b: string | null | undefined) => {
    if (!a || !b || a === "0" || b === "0" || a === b) return;
    domAdj.set(a, [...(domAdj.get(a) ?? []), b]);
    domAdj.set(b, [...(domAdj.get(b) ?? []), a]);
  };
  for (const e of circ.elements) {
    switch (e.kind) {
      case "R":
      case "C":
      case "L":
        linkDom(e.a, e.b);
        break;
      case "D":
        linkDom(e.a, e.k);
        break;
      case "M":
        linkDom(e.d, e.s);
        linkDom(e.d, e.g);
        linkDom(e.s, e.g);
        break;
      case "V":
      case "I":
      case "LOAD":
        linkDom(e.p, e.n);
        break;
      case "REG":
        linkDom(e.vin, e.out);
        linkDom(e.out, e.fb);
        linkDom(e.vin, e.gnd);
        linkDom(e.out, e.gnd);
        break;
    }
  }
  const domainOfNode = new Map<string, number>();
  let nextDomId = 0;
  for (const n of circ.nodes) {
    if (n === "0" || domainOfNode.has(n)) continue;
    const id = nextDomId++;
    const st = [n];
    domainOfNode.set(n, id);
    while (st.length) {
      const cur = st.pop()!;
      for (const nb of domAdj.get(cur) ?? []) {
        if (!domainOfNode.has(nb)) {
          domainOfNode.set(nb, id);
          st.push(nb);
        }
      }
    }
  }

  // ---- Nominal operating point
  // Within each power domain, non-keyed inputs are primary and keyed USB inputs are secondary (OR-ed/programming),
  // so VBUS through an OR-ing diode never masks a mis-set buck output in the same domain, while an isolated
  // USB domain (with no non-keyed primary in its domain) keeps VBUS active so its regulators are verified.
  const sourcesByDom = new Map<number, typeof circ.sources>();
  for (const s of circ.sources) {
    const id = domainOfNode.get(s.node) ?? nextDomId++;
    sourcesByDom.set(id, [...(sourcesByDom.get(id) ?? []), s]);
  }
  const primary: typeof circ.sources = [];
  const secondary: typeof circ.sources = [];
  for (const domSources of sourcesByDom.values()) {
    const domPrimary = domSources.filter((s) => !s.keyed);
    if (domPrimary.length > 0) {
      primary.push(...domPrimary);
      secondary.push(...domSources.filter((s) => s.keyed));
    } else {
      primary.push(...domSources);
    }
  }
  if (secondary.length) circ.assumptions.push(`nominal operating point uses the primary input(s) ${primary.map((s) => s.net).join(", ")}; secondary keyed input(s) ${secondary.map((s) => s.net).join(", ")} off`);
  const nomScen: Scenario = { name: "nominal", disabled: new Set(secondary.map((s) => s.name)) };
  const nomOp = await operatingPoint(circ, nomScen, backend);
  decks.push({ name: "nominal .op", deck: nomOp.deck });
  const nominal: ScenarioResult = { name: "nominal", op: nomOp, ops: elementOps(circ, nomOp, nomScen) };
  const nodeV = (op: OpPoint, net: string | null | undefined) => (net ? op.v.get(circ.netToNode.get(net) ?? "") ?? 0 : 0);

  // ---- Power rails table & IC supply map (for reverse-polarity protection coverage)
  const IC_SUPPLY_ALIAS = /^(VIN|VCC|VDD|VM|VMOT|V_M|VS|VBUS|VPWR|AVDD|DVDD|IOVDD|VDDIO|3V3|5V|VBAT|V_BAT)$/i;
  const icSupplyNets = new Map<string, string[]>();
  for (const c of board.components) {
    if (c.dnp) continue;
    const isIc =
      /^(U|IC|MOD|DRV|AMP|OP)\d/i.test(c.refdes) ||
      /MODULE|WROOM|MINI-1|SOIC|TSSOP|HTSSOP|QFN|QFP|LQFP|TQFP|BGA|DIP-\d|MSOP|SSOP/i.test(c.footprint_name);
    if (!isIc) continue;
    const seenForComp = new Set<string>();
    for (const p of c.pads) {
      if (p.pin_type === "pwr_in" && p.net && !isAnyGround(p.net)) seenForComp.add(p.net);
    }
    if ((c.voltage_rating_mv != null && c.voltage_rating_mv > 0) || seenForComp.size === 0) {
      for (const [alias, padIds] of Object.entries(c.pin_aliases ?? {})) {
        if (!IC_SUPPLY_ALIAS.test(alias)) continue;
        for (const pid of padIds) {
          const net = c.pads.find((p) => p.id === pid)?.net;
          if (net && !isAnyGround(net)) seenForComp.add(net);
        }
      }
    }
    for (const net of seenForComp) {
      icSupplyNets.set(net, [...(icSupplyNets.get(net) ?? []), c.refdes]);
    }
  }

  const regNets = new Set<string>();
  for (const r of circ.regulators) [r.vinNet, r.outNet, r.railNet].forEach((n) => regNets.add(n));
  const rails: RailRow[] = [];
  const railNets = new Set<string>();
  for (const s of circ.sources) railNets.add(s.net);
  for (const n of board.nets ?? []) if (n.power_source && !isAnyGround(n.name)) railNets.add(n.name);
  for (const n of regNets) if (!isAnyGround(n)) railNets.add(n);
  for (const n of icSupplyNets.keys()) if (!isAnyGround(n)) railNets.add(n);
  for (const p of circ.parts.values()) if (p.role === "load" && p.nets.vdd && !isAnyGround(p.nets.vdd)) railNets.add(p.nets.vdd);
  for (const e of circ.seriesEdges) {
    if (railNets.has(e.a) || railNets.has(e.b)) {
      if (!isAnyGround(e.a)) railNets.add(e.a);
      if (!isAnyGround(e.b)) railNets.add(e.b);
    }
  }
  for (const net of [...railNets].sort()) {
    const src = circ.sources.find((s) => s.net === net);
    const reg = circ.regulators.find((r) => r.railNet === net || r.outNet === net);
    const role = src ? `input (${src.volts} V${src.connector ? `, ${src.connector}` : ""})` : reg ? `${reg.refdes} ${reg.type === "buck" ? (reg.outNet === net ? "switch node" : "output") : "output"}` : circ.regulators.some((r) => r.vinNet === net) ? "regulator input" : "rail";
    rails.push({ net, volts: nodeV(nomOp, net), role });
  }

  const bi = new Map<string, string[]>();
  for (const e of circ.seriesEdges) {
    if (e.protective) continue;
    bi.set(e.a, [...(bi.get(e.a) ?? []), e.b]);
    bi.set(e.b, [...(bi.get(e.b) ?? []), e.a]);
  }
  const upstreamOf = (net: string) => {
    const seen = new Set([net]);
    const st = [net];
    while (st.length) for (const nb of bi.get(st.pop()!) ?? []) if (!seen.has(nb)) (seen.add(nb), st.push(nb));
    return seen;
  };

  // ---- Reverse polarity scenarios
  // Add a realistic 20 kΩ off-state bleed impedance on downstream protected rails in the reversed
  // source's domain so nanoamp diode reverse leakage against the 1 GΩ numerical Rleak never swings
  // an open-circuit protected rail to -Vin (while backwards/missing protection still conducts > 100 µA).
  const RP_BLEED_OHMS = 20e3;
  const secondaryNames = new Set(secondary.map((s) => s.name));
  const reverse: ScenarioResult[] = [];
  for (const src of circ.sources) {
    if (src.keyed) continue;
    const up = upstreamOf(src.net);
    const srcDom = domainOfNode.get(src.node);
    const bleeds: Element[] = [];
    for (const net of [...railNets].sort()) {
      if (isAnyGround(net) || up.has(net)) continue;
      const node = circ.netToNode.get(net);
      if (!node || node === "0" || node === src.gndNode) continue;
      if (srcDom !== undefined && domainOfNode.get(node) !== srcDom) continue;
      bleeds.push({ kind: "R", name: `R_RPBLEED_${node}`, a: node, b: src.gndNode, r: RP_BLEED_OHMS, ref: "RPBLEED" });
    }
    const revCirc: Circuit = bleeds.length ? { ...circ, elements: [...circ.elements, ...bleeds] } : circ;
    const scen: Scenario = {
      name: `reverse ${sanitizeCommentLine(src.net)}`,
      sourceValues: new Map([[src.name, -src.volts]]),
      disabled: new Set(
        circ.sources
          .filter((s) => s.name !== src.name && (domainOfNode.get(s.node) === srcDom || secondaryNames.has(s.name)))
          .map((s) => s.name),
      ),
    };
    const op = await operatingPoint(revCirc, scen, backend);
    decks.push({ name: `${sanitizeCommentLine(scen.name)} .op`, deck: op.deck });
    reverse.push({ name: scen.name, op, ops: elementOps(circ, op, scen) });
  }

  const checks: CheckSummary[] = [];
  const opOf = (sr: ScenarioResult, name: string) => sr.ops.get(name);

  // =========================================================================================
  // Check 1: power stress / LED current / short circuit / ground & rail topology
  // =========================================================================================
  {
    const f: Finding[] = [];
    for (const g of circ.isolatedGrounds) {
      f.push({
        check: 1,
        status: "FAIL",
        code: "spice.split_ground",
        net: g.net,
        message: `secondary ground net '${g.net}' is completely isolated from primary ground '${g.primary}' (no 0R resistor, ferrite bead, inductor, or star-tie bond)`,
        hint: `bond '${g.net}' to '${g.primary}' via a 0R resistor, ferrite bead, or single-point star-tie (or merge into '${g.primary}')`,
      });
    }
    for (const fg of circ.floatingGrounds) {
      f.push({
        check: 1,
        status: "FAIL",
        code: "spice.floating_ground",
        net: fg.net,
        message: `floating ground/return net '${fg.net}': ${fg.reason}`,
        hint: `rename '${fg.net}' to 'GND' if it is a typo, or bond it to primary ground via a low-impedance return path`,
      });
    }
    for (const ig of circ.intentionalIsolatedGrounds) {
      f.push({
        check: 1,
        status: "INFO",
        code: "spice.isolated_ground",
        net: ig,
        message: `galvanically isolated return domain '${ig}' is intentionally separated from primary ground`,
      });
    }
    for (const rs of circ.railShorts) {
      f.push({
        check: 1,
        status: "FAIL",
        code: "spice.rail_short",
        net: rs.netA,
        message: `conflicting power rails '${rs.netA}' (${V(rs.voltsA)}) and '${rs.netB}' (${V(rs.voltsB)}) share a DC low-impedance path`,
        hint: `remove the 0R/low-Z link between '${rs.netA}' and '${rs.netB}' or insert an OR-ing diode / power mux`,
      });
    }
    if (!nomOp.converged) {
      f.push({
        check: 1,
        status: "FAIL",
        code: "spice.convergence",
        message: `nominal operating point did not converge${nomOp.notes.length ? ` (${nomOp.notes.join("; ")})` : ""} — power stress checks could not be verified`,
        hint: "check for conflicting voltage sources, shorted supply rails, or disconnected feedback networks",
      });
    }
    for (const p of [...circ.parts.values()].sort((a, b) => a.refdes.localeCompare(b.refdes, "en", { numeric: true }))) {
      if (!nomOp.converged) break;
      if (p.role === "resistor") {
        const eop = opOf(nominal, p.elements[0])!;
        const pw = Math.abs(eop.p);
        if (p.powerRatingW === undefined) {
          if (pw > 1.0) {
            f.push({ check: 1, status: "FAIL", code: "spice.power_stress", refdes: p.refdes, message: `${p.refdes} dissipates ${mW(pw)} (> 1 W) with unknown package rating — exceeds standard SMD resistor limits`, hint: "set power_rating_mw for a power resistor or raise R to reduce dissipation" });
          } else if (pw > 0.25) {
            f.push({ check: 1, status: "WARN", code: "spice.power_stress", refdes: p.refdes, message: `${p.refdes} dissipates ${mW(pw)} but its package rating is unknown`, hint: "set power_rating_mw or use a sized footprint (0603/0805/1206/2512)" });
          }
          continue;
        }
        const ratio = pw / p.powerRatingW;
        const desc = `${p.refdes} ${fmtR(p.value!)} ${p.pkg ?? ""}: ${V(Math.abs(eop.v))} across, ${mA(Math.abs(eop.i))} -> ${mW(pw)} vs ${mW(p.powerRatingW)} rating (${(ratio * 100).toFixed(0)} %)`;
        if (ratio > 1) {
          const need = Object.entries({ "0603": 0.1, "0805": 0.125, "1206": 0.25, "1210": 0.5, "2010": 0.75, "2512": 1 }).find(([, w]) => w * 0.8 >= pw)?.[0];
          f.push({ check: 1, status: "FAIL", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — overstressed`, hint: need ? `use a ${need} or larger package, or raise R to reduce current` : "dissipation exceeds 2512 rating; split across parallel resistors or redesign" });
        } else if (ratio > 0.8) {
          f.push({ check: 1, status: "WARN", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — above 80 % derating`, hint: "derate to <= 80 %: next package size up" });
        } else if (pw > 1e-3) {
          f.push({ check: 1, status: "PASS", code: "spice.power_stress", refdes: p.refdes, message: desc });
        }
      } else if (p.role === "led") {
        const t = taintOf(p.nets.a, p.nets.k);
        const eop = opOf(nominal, p.elements[0])!;
        if (t) {
          f.push({ check: 1, status: "SKIP", code: "spice.led_current", refdes: p.refdes, message: `${p.refdes} LED current not evaluated: series network has unknown value(s) ${t}` });
          continue;
        }
        const m = p.diode!;
        const i = eop.i;
        const vReverse = -eop.v;
        const iReverse = -i;
        const pw = Math.abs(eop.p);
        const msg = `${p.refdes} ${m.label}: I = ${mA(i)}, Vf = ${V(eop.v)}, P = ${mW(pw)}`;
        if (
          (m.bv !== undefined && vReverse > m.bv * 0.95) ||
          iReverse > 1e-5 ||
          (i < 0 && pw > m.pMaxW)
        ) {
          f.push({
            check: 1,
            status: "FAIL",
            code: "spice.led_current",
            refdes: p.refdes,
            message: `${msg} — reverse breakdown (Vr = ${V(vReverse)} vs Vr(max) ${V(m.bv ?? 5)}, Ir = ${mA(iReverse)})`,
            hint: "LED is backwards or exposed to reverse voltage > Vr(max); swap anode/cathode or add a series protection diode",
          });
        } else if (i < 1e-6) {
          f.push({ check: 1, status: "INFO", code: "spice.led_current", refdes: p.refdes, message: `${msg} — off at the DC operating point (switched or unpowered)` });
        } else if (i < 0.5e-3) {
          f.push({ check: 1, status: "WARN", code: "spice.led_current", refdes: p.refdes, message: `${msg} — too dim (< 0.5 mA)`, hint: "lower the series resistor" });
        } else if (i > 0.025) {
          f.push({ check: 1, status: "FAIL", code: "spice.led_current", refdes: p.refdes, message: `${msg} — overdriven (> 25 mA)`, hint: "raise the series resistor (target 1-10 mA for indicators)" });
        } else {
          f.push({ check: 1, status: "PASS", code: "spice.led_current", refdes: p.refdes, message: msg });
        }
      } else if (p.role === "diode" || p.role === "schottky" || p.role === "zener" || p.role === "tvs") {
        const m = p.diode!;
        let iF = 0;
        let pw = 0;
        let iR = 0;
        for (const el of p.elements) {
          const o = opOf(nominal, el)!;
          iF = Math.max(iF, o.i);
          iR = Math.min(iR, o.i);
          pw += Math.abs(o.p);
        }
        if (iF > m.ifMax) {
          f.push({ check: 1, status: "FAIL", code: "spice.short_circuit", refdes: p.refdes, net: p.nets.a ?? undefined, message: `${p.refdes} (${m.label}) conducts ${mA(iF)} forward (> ${mA(m.ifMax)} rating), ${mW(pw)} — short circuit across ${p.nets.a} -> ${p.nets.k}`, hint: "check diode orientation / net assignment" });
        } else if (pw > m.pMaxW) {
          f.push({ check: 1, status: "FAIL", code: "spice.power_stress", refdes: p.refdes, message: `${p.refdes} (${m.label}) dissipates ${mW(pw)} (> ${mW(m.pMaxW)}): ${iR < -1e-4 ? `reverse breakdown current ${mA(-iR)}` : `forward ${mA(iF)}`}`, hint: p.role === "tvs" ? "TVS standoff voltage below the operating rail" : "increase the current-limiting resistance" });
        } else if (pw > 0.8 * m.pMaxW) {
          f.push({ check: 1, status: "WARN", code: "spice.power_stress", refdes: p.refdes, message: `${p.refdes} (${m.label}) dissipates ${mW(pw)} (> 80 % of ${mW(m.pMaxW)})` });
        } else if (pw > 1e-3) {
          f.push({ check: 1, status: "PASS", code: "spice.power_stress", refdes: p.refdes, message: `${p.refdes} (${m.label}) ${iR < -1e-6 ? `reverse ${mA(-iR)}` : `forward ${mA(iF)}`}, ${mW(pw)}` });
        }
      } else if (p.role === "mosfet") {
        const o = opOf(nominal, p.elements[0])!;
        const body = opOf(nominal, p.elements[1]);
        const pw = Math.abs(o.p) + Math.abs(body?.p ?? 0);
        const pm = p.mos!.pMaxW;
        const desc = `${p.refdes} (${p.mos!.label}): Id = ${mA(Math.abs(o.i))}, Vds = ${V(o.v)}, ${mW(pw)} vs ~${mW(pm)} package`;
        if (pw > pm) f.push({ check: 1, status: "FAIL", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — overheats` });
        else if (pw > 0.8 * pm) f.push({ check: 1, status: "WARN", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — above 80 %` });
        else if (Math.abs(o.i) > 1e-3) f.push({ check: 1, status: "PASS", code: "spice.power_stress", refdes: p.refdes, message: desc });
      } else if (p.role === "ldo" || p.role === "buck") {
        const reg = circ.regulators.find((r) => r.refdes === p.refdes)!;
        const o = opOf(nominal, reg.element)!;
        const comp = compByRef.get(p.refdes)!;
        const vin = nodeV(nomOp, reg.vinNet) - nodeV(nomOp, reg.gndNet);
        const iOut = Math.abs(o.i);
        let ratingFailed = false;
        if (reg.vinMaxV !== undefined && vin > reg.vinMaxV * 1.001) {
          ratingFailed = true;
          f.push({
            check: 1,
            status: "FAIL",
            code: "spice.power_stress",
            refdes: p.refdes,
            net: reg.vinNet,
            message: `${p.refdes} (${reg.label}): Vin = ${V(vin)} exceeds max input voltage rating ${V(reg.vinMaxV)}`,
            hint: `lower ${reg.vinNet} below ${V(reg.vinMaxV)} or use a higher-voltage regulator`,
          });
        }
        if (reg.iOutMaxA !== undefined && iOut > reg.iOutMaxA * 1.001) {
          ratingFailed = true;
          f.push({
            check: 1,
            status: "FAIL",
            code: "spice.power_stress",
            refdes: p.refdes,
            net: reg.railNet,
            message: `${p.refdes} (${reg.label}): Iout = ${mA(iOut)} exceeds max output current rating ${mA(reg.iOutMaxA)}`,
            hint: `reduce load current below ${mA(reg.iOutMaxA)} or use a higher-current regulator`,
          });
        }
        if (p.role === "ldo") {
          const pm = LDO_PKG_W.find(([re]) => re.test(comp.footprint_name))?.[1] ?? 0.5;
          const desc = `${p.refdes} LDO: ${V(vin)} -> ${V(o.v)} at ${mA(o.i)} -> ${mW(o.p)} vs ~${mW(pm)} (${comp.footprint_name})`;
          if (o.p > pm) f.push({ check: 1, status: "FAIL", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — thermal overload`, hint: "use a buck, lower the input voltage, or a larger package" });
          else if (o.p > 0.8 * pm) f.push({ check: 1, status: "WARN", code: "spice.power_stress", refdes: p.refdes, message: `${desc} — above 80 %` });
          else if (!ratingFailed) f.push({ check: 1, status: "PASS", code: "spice.power_stress", refdes: p.refdes, message: desc });
        } else if (!ratingFailed) {
          const desc = `${p.refdes} buck: ${V(vin)} -> ${V(nodeV(nomOp, reg.railNet))} at ${mA(iOut)} (Vin max ${reg.vinMaxV !== undefined ? V(reg.vinMaxV) : "n/a"}, Iout max ${reg.iOutMaxA !== undefined ? mA(reg.iOutMaxA) : "n/a"})`;
          f.push({ check: 1, status: "PASS", code: "spice.power_stress", refdes: p.refdes, message: desc });
        }
      }
    }
    for (const s of circ.sources) {
      const o = opOf(nominal, s.name);
      if (!o || !nomOp.converged) continue;
      const netIr = (board.nets ?? []).find((n) => n.name === s.net);
      const isUsb = s.keyed || (/^(VBUS|USB)/i.test(s.net) && s.volts <= 5.5);
      const classCurrentA = netIr?.class?.current_ma && netIr.class.current_ma > 0 ? netIr.class.current_ma / 1000 : null;
      const iThreshA = classCurrentA !== null ? classCurrentA * 1.5 : isUsb ? 3.0 : 5.0;
      const iAbs = Math.abs(o.i);
      const pAbs = Math.abs(o.p);
      const declaresHighPower = classCurrentA !== null && s.volts * classCurrentA * 1.5 >= pAbs;
      if (iAbs > iThreshA) {
        f.push({
          check: 1,
          status: "FAIL",
          code: "spice.short_circuit",
          net: s.net,
          message: `input ${s.net} (${s.volts} V) sources ${eng(iAbs, "A")} (> ${eng(iThreshA, "A")} ${classCurrentA !== null ? `1.5x net class ${eng(classCurrentA, "A")}` : isUsb ? "USB 5 V budget" : "default rail budget"}) at the operating point — short circuit`,
          hint: "a low-impedance path from the rail to ground or another rail exists (see diode/resistor/rail findings)",
        });
      } else if (!declaresHighPower && pAbs > 50) {
        f.push({
          check: 1,
          status: "FAIL",
          code: "spice.short_circuit",
          net: s.net,
          message: `input ${s.net} (${s.volts} V) draws ${mW(pAbs)} (${eng(iAbs, "A")}) > 50 W undeclared rail power limit — excessive load or partial short`,
          hint: "check for low-impedance faults or declare net class current_ma if this is an intentional high-power rail",
        });
      } else {
        f.push({ check: 1, status: "INFO", code: "spice.supply", net: s.net, message: `input ${s.net}: ${s.volts} V x ${mA(o.i)} = ${mW(o.p)}` });
      }
    }
    checks.push({ id: 1, title: "Power stress, LED current and short circuits", status: worst(f), findings: f });
  }

  // =========================================================================================
  // Check 2: regulator outputs vs rail names
  // =========================================================================================
  {
    const f: Finding[] = [];
    for (const r of circ.regulators) {
      const el = circ.elements.find((e) => e.name === r.element) as Extract<Element, { kind: "REG" }>;
      if (r.fbUnknown.length > 0) {
        f.push({
          check: 2,
          status: "FAIL",
          code: "spice.rail_regulation",
          refdes: r.refdes,
          net: r.railNet,
          message: `${r.refdes} output not verified (critical feedback resistor values unknown): ${r.setpointBasis}`,
          hint: `set numeric resistance values on feedback divider resistor(s): ${r.fbUnknown.join(", ")}`,
        });
        continue;
      }
      if (r.rTop && r.rTopNet && r.rTopNet !== r.railNet && r.rTopNet !== r.outNet) {
        f.push({
          check: 2,
          status: "FAIL",
          code: "spice.rail_regulation",
          refdes: r.refdes,
          net: r.railNet,
          message: `${r.refdes} feedback top resistor ${r.rTop.refdes} connects to '${r.rTopNet}' instead of output rail '${r.railNet}'`,
          hint: `reconnect ${r.rTop.refdes} from '${r.rTopNet}' to '${r.railNet}'`,
        });
        if (!nomOp.converged) {
          f.push({
            check: 2,
            status: "FAIL",
            code: "spice.convergence",
            refdes: r.refdes,
            net: r.railNet,
            message: `${r.refdes}: nominal operating point did not converge — rail regulation could not be verified`,
            hint: "verify regulator feedback (FB/VSENSE) divider connectivity and input supply",
          });
        }
        continue;
      }
      if (r.setpointBasis.startsWith("ASSUMED")) {
        f.push({ check: 2, status: "SKIP", code: "spice.rail_regulation", refdes: r.refdes, net: r.railNet, message: `${r.refdes} output not verified: ${r.setpointBasis}` });
        continue;
      }
      const target = r.targetFromName ?? r.vsetExpected;
      if (target === null) {
        f.push({ check: 2, status: "SKIP", code: "spice.rail_regulation", refdes: r.refdes, net: r.railNet, message: `${r.refdes}: no target voltage (rail '${r.railNet}' has no voltage in its name)` });
        continue;
      }
      if (!nomOp.converged) {
        f.push({
          check: 2,
          status: "FAIL",
          code: "spice.convergence",
          refdes: r.refdes,
          net: r.railNet,
          message: `${r.refdes}: nominal operating point did not converge — rail regulation could not be verified`,
          hint: "verify regulator feedback (FB/VSENSE) divider connectivity and input supply",
        });
        continue;
      }
      const vout = nodeV(nomOp, r.railNet);
      const vin = nodeV(nomOp, r.vinNet);
      const err = (vout - target) / target;
      const head = `${r.refdes} ${r.label}: ${r.railNet} = ${V(vout)} (target ${V(target)} from ${r.targetFromName !== null ? `rail name '${r.railNet}'` : "setpoint"}, ${(err * 100).toFixed(2)} %); ${r.setpointBasis}`;
      const dropout = r.type === "ldo" ? vin - el.vdrop < (el.vset ?? r.vsetExpected ?? target) - 1e-3 : vin * el.dmax < (r.vsetExpected ?? target) - 1e-3;
      const uvlo = r.type === "buck" && vin < el.uvlo;
      if (Math.abs(err) <= 0.05) {
        f.push({ check: 2, status: "PASS", code: "spice.rail_regulation", refdes: r.refdes, net: r.railNet, message: head });
        continue;
      }
      let hint: string | undefined;
      let why = "";
      if (uvlo) why = ` — input ${V(vin)} below UVLO ${V(el.uvlo)}`;
      else if (dropout) why = r.type === "ldo" ? ` — in dropout (Vin ${V(vin)} < Vout + ${V(el.vdrop)})` : ` — at max duty (Vin ${V(vin)} x ${el.dmax})`;
      if (r.rTop && r.rBot && r.type === "buck" && !dropout && !uvlo) {
        const rb = r.rTop.r / (target / r.vref - 1);
        const rt = r.rBot.r * (target / r.vref - 1);
        hint = `for ${V(target)}: ${r.rBot.refdes} = ${fmtR(rb)} (with ${r.rTop.refdes} ${fmtR(r.rTop.r)}) or ${r.rTop.refdes} = ${fmtR(rt)} (with ${r.rBot.refdes} ${fmtR(r.rBot.r)})`;
      } else if (dropout && r.type === "ldo") hint = `raise ${r.vinNet} to >= ${V(target + el.vdrop)} or use a lower-dropout LDO`;
      f.push({ check: 2, status: "FAIL", code: "spice.rail_regulation", refdes: r.refdes, net: r.railNet, message: `${head}${why} — outside ±5 %`, hint });
    }
    if (circ.regulators.length === 0) f.push({ check: 2, status: "SKIP", code: "spice.rail_regulation", message: "no buck / LDO regulators recognised" });
    checks.push({ id: 2, title: "Regulator output vs rail name (±5 %)", status: worst(f), findings: f });
  }

  // =========================================================================================
  // Check 3: reverse polarity + Vgs(max)
  // =========================================================================================
  {
    const f: Finding[] = [];
    for (const src of circ.sources) {
      if (src.keyed) {
        f.push({ check: 3, status: "SKIP", code: "spice.reverse_polarity", net: src.net, message: `${src.net}: keyed connector (${src.connector}) — reverse insertion impossible, not tested` });
        continue;
      }
      const sr = reverse.find((r) => r.name === `reverse ${sanitizeCommentLine(src.net)}`)!;
      if (!sr.op.converged) {
        f.push({
          check: 3,
          status: "FAIL",
          code: "spice.convergence",
          net: src.net,
          message: `reverse-polarity operating point for ${src.net} did not converge${sr.op.notes.length ? ` (${sr.op.notes.join("; ")})` : ""} — reverse-polarity protection could not be verified`,
        });
        continue;
      }
      const up = upstreamOf(src.net);
      // Everything behind the protection element, plus every regulator input / IC supply even if it sits
      // directly on the input (an unprotected regulator VIN or IC supply such as DRV8833 VM is exactly what this check must catch).
      const mustProtect = new Set<string>([
        ...circ.regulators.map((r) => r.vinNet),
        ...[...circ.parts.values()].filter((p) => p.role === "load").map((p) => p.nets.vdd!),
        ...icSupplyNets.keys(),
      ]);
      const protectedNets = [...railNets].filter((n) => !isAnyGround(n) && (!up.has(n) || mustProtect.has(n))).sort();
      if (protectedNets.length === 0) {
        f.push({ check: 3, status: "SKIP", code: "spice.reverse_polarity", net: src.net, message: `${src.net}: no downstream rails to protect` });
        continue;
      }
      const worstNet = protectedNets.reduce((a, b) => (nodeV(sr.op, a) <= nodeV(sr.op, b) ? a : b));
      const vw = nodeV(sr.op, worstNet);
      const isrc = Math.abs(opOf(sr, src.name)?.i ?? 0);
      const victims: string[] = [];
      const regVictimRefs = new Set<string>();
      for (const r of circ.regulators) {
        if (nodeV(sr.op, r.vinNet) < -0.5) {
          victims.push(`${r.refdes} VIN ${V(nodeV(sr.op, r.vinNet))}`);
          regVictimRefs.add(r.refdes);
        }
      }
      for (const [net, refs] of icSupplyNets.entries()) {
        const vn = nodeV(sr.op, net);
        if (vn < -0.5) {
          for (const ref of refs) {
            if (!regVictimRefs.has(ref)) victims.push(`${ref} ${net} ${V(vn)}`);
          }
        }
      }
      const hot = [...sr.ops.values()].filter((o) => o.kind === "D" && o.i > 0.5).map((o) => `${o.ref} ${mA(o.i)}`);
      const tag = `${src.net} reversed (${V(-src.volts)}, others off)`;
      const unprotectedDirect = up.has(worstNet);
      const reverseFault = vw < -0.5 && (unprotectedDirect || isrc >= 100e-6);
      if (reverseFault) {
        f.push({
          check: 3,
          status: "FAIL",
          code: "spice.reverse_polarity",
          net: worstNet,
          message: `${tag}: protected rail ${worstNet} reaches ${V(vw)} (< -0.5 V)${victims.length ? `; ${victims.join(", ")}` : ""}; reverse current ${eng(isrc, "A")}${hot.length ? ` via ${hot.join(", ")}` : ""}`,
          hint: "add a series reverse-protection element (P-FET with gate-source Zener, or Schottky) between the input and the rails",
        });
      } else {
        const blocker = [...circ.parts.values()].find((p) => p.role === "mosfet" && up.has(p.nets.d ?? "") && !up.has(p.nets.s ?? "")) ?? [...circ.parts.values()].find((p) => (p.role === "schottky" || p.role === "diode") && up.has(p.nets.a ?? "") && !up.has(p.nets.k ?? ""));
        f.push({ check: 3, status: "PASS", code: "spice.reverse_polarity", net: src.net, message: `${tag}: lowest protected rail ${worstNet} = ${V(vw)}, reverse current ${mA(isrc)}${blocker ? ` (blocked by ${blocker.refdes})` : ""}; rails checked: ${protectedNets.join(", ")}` });
      }
    }
    // Vgs(max) in every scenario
    for (const p of [...circ.parts.values()].filter((x) => x.role === "mosfet").sort((a, b) => a.refdes.localeCompare(b.refdes, "en", { numeric: true }))) {
      const t = taintOf(p.nets.g);
      if (t) {
        f.push({ check: 3, status: "SKIP", code: "spice.vgs_max", refdes: p.refdes, message: `${p.refdes} Vgs not evaluated: gate network has unknown value(s) ${t}` });
        continue;
      }
      let worstVgs = 0;
      let where = "";
      let evaluated = 0;
      const failedScens: string[] = [];
      for (const sr of [nominal, ...reverse]) {
        if (!sr.op.converged) {
          failedScens.push(sr.name);
          continue;
        }
        evaluated++;
        const vgs = opOf(sr, p.elements[0])?.vgs ?? 0;
        if (Math.abs(vgs) > Math.abs(worstVgs)) (worstVgs = vgs), (where = sr.name);
      }
      const m = p.mos!;
      if (evaluated === 0) {
        f.push({
          check: 3,
          status: "FAIL",
          code: "spice.convergence",
          refdes: p.refdes,
          message: `${p.refdes} Vgs(max) could not be verified: operating point did not converge (${failedScens.join(", ")})`,
        });
      } else if (Math.abs(worstVgs) > m.vgsMax) {
        f.push({ check: 3, status: "FAIL", code: "spice.vgs_max", refdes: p.refdes, message: `${p.refdes} (${m.label}) |Vgs| = ${V(Math.abs(worstVgs))} in ${where} exceeds Vgs(max) ±${m.vgsMax} V`, hint: `clamp gate-source with a Zener below ${m.vgsMax} V (e.g. 12-15 V) and a gate resistor` });
      } else if (failedScens.length > 0) {
        f.push({
          check: 3,
          status: "FAIL",
          code: "spice.convergence",
          refdes: p.refdes,
          message: `${p.refdes} Vgs(max) only partially verified (did not converge for: ${failedScens.join(", ")})`,
        });
      } else {
        f.push({ check: 3, status: "PASS", code: "spice.vgs_max", refdes: p.refdes, message: `${p.refdes} max |Vgs| = ${V(Math.abs(worstVgs))}${where ? ` (${where})` : ""} <= ${m.vgsMax} V` });
      }
    }
    if (circ.sources.length === 0) f.push({ check: 3, status: "SKIP", code: "spice.reverse_polarity", message: "no input supply detected (no connector / power_source() net with a voltage)" });
    checks.push({ id: 3, title: "Reverse polarity and Vgs(max)", status: worst(f), findings: f });
  }

  // =========================================================================================
  // Check 4: EN/NRST RC release + gate drive (.tran)
  // =========================================================================================
  const trans: TranRecord[] = [];
  {
    const f: Finding[] = [];
    const loads = [...circ.parts.values()].filter((p) => p.role === "load");
    const loadRefs = new Set(loads.map((p) => p.refdes));
    const twoTerm = (net: string) =>
      circ.elements.filter(
        (e): e is Extract<Element, { kind: "R" | "C" | "D" }> =>
          (e.kind === "R" && (e.a === circ.netToNode.get(net) || e.b === circ.netToNode.get(net))) ||
          (e.kind === "C" && (e.a === circ.netToNode.get(net) || e.b === circ.netToNode.get(net))) ||
          (e.kind === "D" && (e.a === circ.netToNode.get(net) || e.k === circ.netToNode.get(net))),
      );

    /** Local RC sub-circuit around `net`: every R/C/D on the net, far ends held at their DC op voltage (stepped at t=0). */
    const localCircuit = (net: string, extra: Element[], drive: Map<string, number>): Circuit => {
      const node = circ.netToNode.get(net)!;
      const els: Element[] = [];
      const far = new Map<string, number>();
      const farOf = (n: string) => {
        if (n === "0" || n === node) return n;
        if (!far.has(n)) far.set(n, drive.get(n) ?? nomOp.v.get(n) ?? 0);
        return n;
      };
      for (const e of twoTerm(net)) {
        if (e.kind === "D") els.push({ ...e, a: farOf(e.a), k: farOf(e.k) });
        else els.push({ ...e, a: farOf(e.a), b: farOf(e.b) });
      }
      for (const e of extra) {
        if (e.kind === "C" || e.kind === "R") els.push({ ...e, a: farOf(e.a), b: farOf(e.b) });
        else els.push(e);
      }
      for (const [n, v] of [...far.entries()].sort()) els.push({ kind: "V", name: `VSTEP_${n.toUpperCase()}`, p: n, n: "0", v, ramp: 1e-9 });
      const nodes = [...new Set([node, ...far.keys()])].filter((n) => n !== "0").sort();
      return { ...circ, nodes, elements: els, sources: [], regulators: [] };
    };
    const thevenin = (net: string, cTot: number) => {
      let g = 0;
      for (const e of twoTerm(net)) if (e.kind === "R") g += 1 / e.r;
      return g > 0 ? cTot / g : 0;
    };
    /** Effective (sign-corrected) Vgs waveform from probed gate and source nodes. */
    const vgsWaveform = (tr: TranResult, g: string, sN: string, m: MosModel): number[] => {
      const vg = tr.v.get(g) ?? [];
      const vs = sN === "0" ? vg.map(() => 0) : tr.v.get(sN) ?? vg.map(() => nomOp.v.get(sN) ?? 0);
      return vg.map((x, k) => (m.type === "N" ? x - vs[k] : vs[k] - x));
    };
    /** Time after which the waveform stays within ±tol·|final| of its final value. */
    const settleTime = (t: number[], w: number[], fin: number, tol: number): number | null => {
      for (let k = w.length - 1; k >= 0; k--) if (Math.abs(w[k] - fin) > tol * Math.abs(fin)) return k + 1 < t.length ? t[k + 1] : null;
      return t[0] ?? null;
    };
    const crossTime = (t: number[], v: number[], level: number): number | null => {
      for (let k = 1; k < v.length; k++) {
        if ((v[k - 1] - level) * (v[k] - level) <= 0 && v[k] !== v[k - 1]) return t[k - 1] + ((level - v[k - 1]) * (t[k] - t[k - 1])) / (v[k] - v[k - 1]);
      }
      return null;
    };

    // ---- EN / NRST
    if (!nomOp.converged) {
      f.push({
        check: 4,
        status: "FAIL",
        code: "spice.convergence",
        message: "nominal operating point did not converge — timing and gate-drive checks could not be verified",
      });
    }
    // Actively driven power/regulator rails (buck/LDO outputs, supply inputs, IC VOUT/SW/OUT/pwr_out)
    // must NOT be treated as passive high-impedance RC timing nodes when an IC's EN pin is tied to them.
    const REG_OUT_ALIAS = /^(VOUT|OUT|VO|SW|PH|LX|VSW|VREG)$/i;
    const activelyDrivenRails = new Set<string>();
    for (const r of circ.regulators) {
      activelyDrivenRails.add(r.railNet);
      activelyDrivenRails.add(r.outNet);
    }
    for (const s of circ.sources) activelyDrivenRails.add(s.net);
    for (const n of board.nets ?? []) if (n.power_source) activelyDrivenRails.add(n.name);
    for (const c of board.components) {
      if (c.dnp) continue;
      if (!loadRefs.has(c.refdes) && !/^(U|IC|MOD|REG|VR)\d/i.test(c.refdes)) continue;
      for (const p of c.pads) {
        if (p.pin_type === "pwr_out" && p.net && !isAnyGround(p.net)) activelyDrivenRails.add(p.net);
      }
      for (const [alias, pads] of Object.entries(c.pin_aliases ?? {})) {
        if (!REG_OUT_ALIAS.test(alias)) continue;
        for (const pid of pads) {
          const net = c.pads.find((p) => p.id === pid)?.net;
          if (net && !isAnyGround(net)) activelyDrivenRails.add(net);
        }
      }
    }

    const enNets = new Map<string, string>();
    for (const c of board.components) {
      if (!nomOp.converged) break;
      if (!loadRefs.has(c.refdes) && !/^(U|IC|MOD)\d/i.test(c.refdes)) continue;
      for (const [alias, pads] of Object.entries(c.pin_aliases ?? {})) {
        if (!EN_PIN.test(alias)) continue;
        for (const pid of pads) {
          const net = c.pads.find((p) => p.id === pid)?.net;
          if (net && !isAnyGround(net) && !activelyDrivenRails.has(net) && !enNets.has(net)) {
            enNets.set(net, `${c.refdes}.${alias}`);
          }
        }
      }
    }
    if (nomOp.converged) {
      for (const n of board.nets ?? []) {
        if (EN_PIN.test(n.name) && !activelyDrivenRails.has(n.name) && !enNets.has(n.name)) {
          enNets.set(n.name, n.name);
        }
      }
    }
    for (const [net, pin] of [...enNets.entries()].sort()) {
      const node = circ.netToNode.get(net);
      if (!node) continue;
      const t = taintOf(net);
      if (t) {
        f.push({ check: 4, status: "SKIP", code: "spice.rc_timing", net, message: `${pin} (${net}) RC delay not evaluated: unknown value(s) ${t}` });
        continue;
      }
      const ups = twoTerm(net).filter((e): e is Extract<Element, { kind: "R" }> => e.kind === "R").filter((e) => {
        const other = e.a === node ? e.b : e.a;
        return other !== "0" && (nomOp.v.get(other) ?? 0) > 1;
      });
      const caps = twoTerm(net).filter((e): e is Extract<Element, { kind: "C" }> => e.kind === "C");
      if (ups.length === 0) {
        f.push({ check: 4, status: "SKIP", code: "spice.rc_timing", net, message: `${pin} (${net}): no external pull-up to a powered rail (internal pull-up assumed)` });
        continue;
      }
      const rail = ups[0].a === node ? ups[0].b : ups[0].a;
      const vrail = nomOp.v.get(rail) ?? 0;
      const cTot = caps.reduce((s, c) => s + c.c, 0);
      const tau = thevenin(net, cTot);
      if (cTot === 0) {
        f.push({ check: 4, status: "WARN", code: "spice.rc_timing", net, refdes: ups[0].ref, message: `${pin} (${net}): pull-up ${ups[0].ref} without a delay capacitor — released before the supply settles`, hint: "add 1 µF from EN to GND (τ = R·C ≈ 10 ms with 10 kΩ)" });
        continue;
      }
      const sub = localCircuit(net, [], new Map());
      const tstop = Math.max(20 * tau, 1e-6);
      const tr = await transient(sub, tstop, [node], backend);
      const safePin = sanitizeCommentLine(pin);
      decks.push({ name: `${safePin} RC .tran`, deck: tr.deck });
      trans.push({ label: `${safePin} RC release`, refdes: safePin.split(".")[0], net, result: tr });
      const wave = tr.v.get(node) ?? [];
      const t07 = tr.ok ? crossTime(tr.t, wave, 0.7 * vrail) : null;
      const desc = `${pin} (${net}): ${ups.map((u) => `${u.ref} ${fmtR(u.r)}`).join(" + ")} to ${circ.nodeToNet.get(rail)} (${V(vrail)}), C = ${eng(cTot, "F")}, τ = ${eng(tau, "s")}`;
      if (!tr.ok) f.push({ check: 4, status: "FAIL", code: "spice.convergence", net, message: `${desc}: transient simulation did not converge${tr.notes.length ? ` (${tr.notes.join("; ")})` : ""}` });
      else if (t07 === null) f.push({ check: 4, status: "WARN", code: "spice.rc_timing", net, message: `${desc}: never reaches 0.7·V (${V(0.7 * vrail)}) — held in reset`, hint: "check for a pull-down fighting the pull-up" });
      else if (t07 < 100e-6) f.push({ check: 4, status: "WARN", code: "spice.rc_timing", net, message: `${desc}: t(0.7 V) = ${eng(t07, "s")} < 100 µs — released before the rail settles`, hint: "increase the EN capacitor (ESP32: 1 µF with 10 kΩ)" });
      else if (t07 > 1) f.push({ check: 4, status: "WARN", code: "spice.rc_timing", net, message: `${desc}: t(0.7 V) = ${eng(t07, "s")} > 1 s — very slow reset release` });
      else f.push({ check: 4, status: "PASS", code: "spice.rc_timing", net, message: `${desc}: t(0.7 V) = ${eng(t07, "s")} (.tran)` });
    }

    // ---- MOSFET gate drive
    const gpioNets = new Set<string>();
    for (const l of loads) {
      const c = compByRef.get(l.refdes)!;
      for (const p of c.pads) if (p.net && !isGroundNet(p.net) && p.net !== l.nets.vdd && !enNets.has(p.net)) gpioNets.add(p.net);
    }
    const gpioHigh = (net: string) => {
      const l = loads.find((x) => compByRef.get(x.refdes)!.pads.some((p) => p.net === net));
      return { v: l ? nomOp.v.get(circ.netToNode.get(l.nets.vdd!)!) ?? 3.3 : 3.3, by: l?.refdes ?? "GPIO" };
    };
    for (const p of [...circ.parts.values()].filter((x) => x.role === "mosfet").sort((a, b) => a.refdes.localeCompare(b.refdes, "en", { numeric: true }))) {
      if (!nomOp.converged) break;
      const m = p.mos as MosModel;
      const gNet = p.nets.g;
      const sNet = p.nets.s!;
      if (!gNet) {
        f.push({ check: 4, status: "FAIL", code: "spice.gate_drive", refdes: p.refdes, message: `${p.refdes} gate is unconnected (floating gate)` });
        continue;
      }
      const t = taintOf(gNet);
      if (t) {
        f.push({ check: 4, status: "SKIP", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${p.refdes} gate drive not evaluated: unknown value(s) ${t}` });
        continue;
      }
      const gNode = circ.netToNode.get(gNet)!;
      const sNode = circ.netToNode.get(sNet)!;
      const series = twoTerm(gNet).filter((e): e is Extract<Element, { kind: "R" }> => e.kind === "R").find((e) => gpioNets.has(circ.nodeToNet.get(e.a === gNode ? e.b : e.a) ?? ""));
      const direct = gpioNets.has(gNet);
      const ciss: Element = { kind: "C", name: `CISS_${p.refdes}`, a: gNode, b: sNode, c: m.ciss };
      if (series || direct) {
        const drvNet = series ? circ.nodeToNet.get(series.a === gNode ? series.b : series.a)! : gNet;
        const hi = gpioHigh(drvNet);
        const drvNode = circ.netToNode.get(drvNet)!;
        // GPIO modeled as a stepped source behind 30 Ω output impedance (assumption).
        let sub: Circuit;
        if (direct) {
          const drvInt = `${gNode}_gpio`;
          sub = localCircuit(gNet, [ciss, { kind: "R", name: "RGPIO", a: drvInt, b: gNode, r: 30 }], new Map());
          sub.elements.push({ kind: "V", name: "VGPIO", p: drvInt, n: "0", v: hi.v, ramp: 1e-9 });
          sub.nodes = [...new Set([...sub.nodes, drvInt])].sort();
        } else {
          const drvInt = `${drvNode}_gpio`;
          sub = localCircuit(gNet, [ciss], new Map([[drvNode, 0]]));
          sub.elements = sub.elements.filter((e) => !(e.kind === "V" && e.p === drvNode));
          sub.elements.push({ kind: "R", name: "RGPIO", a: drvInt, b: drvNode, r: 30 }, { kind: "V", name: "VGPIO", p: drvInt, n: "0", v: hi.v, ramp: 1e-9 });
          sub.nodes = [...new Set([...sub.nodes, drvInt, drvNode])].sort();
        }
        const rs = (series?.r ?? 0) + 30;
        const tstop = Math.max(20 * rs * m.ciss, 50e-9);
        const tr = await transient(sub, tstop, [gNode, sNode === "0" ? gNode : sNode], backend);
        const safeRef = sanitizeCommentLine(p.refdes);
        decks.push({ name: `${safeRef} gate .tran`, deck: tr.deck });
        trans.push({ label: `${safeRef} gate drive`, refdes: safeRef, net: gNet, result: tr });
        const vgsWave = vgsWaveform(tr, gNode, sNode, m);
        const final = vgsWave[vgsWave.length - 1] ?? 0;
        const t10 = crossTime(tr.t, vgsWave, 0.1 * final);
        const t90 = crossTime(tr.t, vgsWave, 0.9 * final);
        const rise = t10 !== null && t90 !== null ? t90 - t10 : null;
        const rdsAt = final > m.vth ? 1 / (m.kp * (final - m.vth)) : Infinity;
        const desc = `${p.refdes} (${m.label}) driven by ${hi.by} ${drvNet} (${V(hi.v)} high${series ? ` via ${series.ref} ${fmtR(series.r)}` : ""}, 30 Ω GPIO assumed), Ciss ${eng(m.ciss, "F")}: final |Vgs| = ${V(final)}, 10-90 % rise ${rise === null ? "n/a" : eng(rise, "s")}`;
        if (!tr.ok) f.push({ check: 4, status: "FAIL", code: "spice.convergence", refdes: p.refdes, net: gNet, message: `${p.refdes} gate .tran did not converge: ${tr.notes.join("; ")}` });
        else if (final < m.vth + 0.5) f.push({ check: 4, status: "FAIL", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${desc} — below Vth + 0.5 V (${V(m.vth + 0.5)}): FET will not turn on`, hint: "use a logic-level FET or a gate driver / level shifter" });
        else if (final < m.vgsRated - 1e-3) f.push({ check: 4, status: "WARN", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${desc} — below the ${m.vgsRated} V at which Rds(on) ${eng(m.rdsOn, "Ω")} is specified (est. ${eng(rdsAt, "Ω")})`, hint: "use a FET specified at <= 2.5 V gate drive (e.g. AO3400A) or a gate driver" });
        else if (rise !== null && rise > 1e-6) f.push({ check: 4, status: "WARN", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${desc} — slow edge (> 1 µs) increases switching loss`, hint: "reduce the gate resistor" });
        else f.push({ check: 4, status: "PASS", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: desc });
        continue;
      }
      // Static (power-path) gate: evaluate the full-circuit DC op
      const o = opOf(nominal, p.elements[0]);
      const body = opOf(nominal, p.elements[1]);
      if (!o || !nomOp.converged) continue;
      const vgsEff = m.type === "N" ? o.vgs! : -o.vgs!;
      const ibody = Math.abs(body?.i ?? 0);
      const ich = Math.abs(o.i);
      // turn-on time of the static network (informational)
      const cTot = m.ciss + twoTerm(gNet).filter((e) => e.kind === "C").reduce((s, e) => s + (e as { c: number }).c, 0);
      const tau = thevenin(gNet, cTot);
      let ton = "";
      let staticTranFailed: string | null = null;
      if (tau > 0) {
        const sub = localCircuit(gNet, [ciss], new Map());
        const tr = await transient(sub, Math.max(20 * tau, 1e-6), [gNode, sNode], backend);
        const safeRef = sanitizeCommentLine(p.refdes);
        decks.push({ name: `${safeRef} gate .tran`, deck: tr.deck });
        trans.push({ label: `${safeRef} power-up gate`, refdes: safeRef, net: gNet, result: tr });
        if (!tr.ok) {
          staticTranFailed = tr.notes.join("; ");
        } else {
          const w = vgsWaveform(tr, gNode, sNode, m);
          const fin = w[w.length - 1] ?? 0;
          const ts = fin > m.vth ? settleTime(tr.t, w, fin, 0.1) : null;
          if (ts !== null) ton = `, gate settles to ±10 % in ${eng(ts, "s")} after power-up (.tran)`;
        }
      }
      if (staticTranFailed !== null) {
        f.push({ check: 4, status: "FAIL", code: "spice.convergence", refdes: p.refdes, net: gNet, message: `${p.refdes} power-up gate .tran did not converge${staticTranFailed ? `: ${staticTranFailed}` : ""}` });
        continue;
      }
      const desc = `${p.refdes} (${m.label}) static gate ${gNet}: Vgs = ${V(o.vgs!)}, channel ${mA(ich)}, body diode ${mA(ibody)}${ton}`;
      if (ibody > 1e-3 && ibody > ich) f.push({ check: 4, status: "FAIL", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${desc} — FET not enhanced, load current flows through the body diode`, hint: "pull the gate below the source (P-FET) / above it (N-FET) by >= the rated Vgs" });
      else if (ich > 1e-3 && vgsEff < m.vgsRated - 1e-3) f.push({ check: 4, status: "WARN", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: `${desc} — |Vgs| below the ${m.vgsRated} V Rds(on) rating` });
      else f.push({ check: 4, status: ich > 1e-3 ? "PASS" : "INFO", code: "spice.gate_drive", refdes: p.refdes, net: gNet, message: ich > 1e-3 ? desc : `${desc} — off at the DC operating point` });
    }
    if (f.length === 0) f.push({ check: 4, status: "SKIP", code: "spice.rc_timing", message: "no EN/NRST RC networks or MOSFET gates found" });
    checks.push({ id: 4, title: "EN/NRST RC timing and MOSFET gate drive (.tran)", status: worst(f), findings: f });
  }

  return { backend, circuit: circ, nominal, reverse, trans, rails, checks, decks };
}

