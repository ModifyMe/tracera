import { describe, expect, test } from "bun:test";
import { chmodSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";

import { analyzeBoard } from "../src/checks.ts";
import { handleRpcRequest, PLUGIN_INFO, processNdjsonLine } from "../src/index.ts";
import type { BoardIr, ComponentIr } from "../src/ir.ts";
import { buildCircuit, Circuit, diodeModelFor, emitDeck, isIsolatedGroundNet, ldoFixedVoltage, looksLikeGroundTypo, mosfetModelFor, regulatorSpecFor, sanitizeSpiceName } from "../src/models.ts";
import { renderDecks, renderJson, renderMarkdown, violationsOf } from "../src/report.ts";
import {
  chooseBackend,
  diodeCurrent,
  mnaOp,
  mnaTran,
  operatingPoint,
  parseNgspiceOp,
  parseNgspiceTran,
  runNgspice,
} from "../src/solver.ts";
import { netNameVoltage, parsePassiveValue } from "../src/values.ts";
import {
  bypassedReverseFetBoard,
  cleanBoard,
  comp,
  labelledBoard,
  missingZenerBoard,
  overstressedResistorBoard,
  shuntDiodeBoard,
  wrongFeedbackBoard,
} from "./boards.ts";

const ROOT = resolve(import.meta.dir, "..");
const MNA = { backend: "mna" };

function part(value: string, extra: Partial<ComponentIr> = {}, ref = "D1", fp = "D_SMA"): ComponentIr {
  return comp(ref, fp, value, [["1", "A"], ["2", "B"]], {}, extra);
}

function railV(a: Awaited<ReturnType<typeof analyzeBoard>>, net: string): number {
  return a.nominal.op.v.get(a.circuit.netToNode.get(net)!)!;
}

describe("value normalization", () => {
  test("passives", () => {
    const cases: [string, "R" | "C" | "L", number | null][] = [
      ["10k", "R", 10e3], ["4k7", "R", 4.7e3], ["0R", "R", 1e-3], ["4R7", "R", 4.7], ["2M2", "R", 2.2e6], ["31.6k", "R", 31.6e3],
      ["1k 1%", "R", 1e3], ["100nF", "C", 100e-9], ["10uF/50V", "C", 10e-6], ["22uH", "L", 22e-6], ["FB TOP", "R", null],
    ];
    for (const [raw, kind, want] of cases) {
      const got = parsePassiveValue(raw, kind);
      if (want === null) expect(got).toBeNull();
      else expect(got!).toBeCloseTo(want, 12);
    }
  });
  test("rail names", () => {
    expect(netNameVoltage("VIN24")).toBe(24);
    expect(netNameVoltage("24V")).toBe(24);
    expect(netNameVoltage("VBUS")).toBe(5);
    expect(netNameVoltage("5V")).toBe(5);
    expect(netNameVoltage("3V3")).toBeCloseTo(3.3, 9);
    expect(netNameVoltage("GND")).toBeNull();
  });
});

describe("behavioral model library", () => {
  test("diode families and forward voltages", () => {
    const at = (value: string, i: number, fp = "D_SMA") => {
      const m = diodeModelFor(part(value, {}, "D1", fp), "D").model;
      // terminal voltage where the model carries `i`
      let lo = -1, hi = 10;
      for (let k = 0; k < 200; k++) {
        const mid = (lo + hi) / 2;
        if (diodeCurrent(m, mid) > i) hi = mid;
        else lo = mid;
      }
      return { m, vf: lo };
    };
    for (const sch of ["SS14", "SS56"]) {
      const { m, vf } = at(sch, 0.1);
      expect(m.kind).toBe("schottky");
      expect(vf).toBeCloseTo(0.35, 2);
    }
    expect(at("1N4148W", 0.01, "D_SOD-123").vf).toBeCloseTo(0.7, 2);
    const red = at("RED", 0.02, "LED_0805");
    expect(red.m.kind).toBe("led");
    expect(red.vf).toBeCloseTo(2.0, 2);
    expect(at("GREEN", 0.02, "LED_0805").vf).toBeCloseTo(2.0, 2);
    expect(at("BLUE", 0.02, "LED_0805").vf).toBeCloseTo(3.0, 2);
    expect(at("WHITE", 0.02, "LED_0805").vf).toBeCloseTo(3.0, 2);
    const z = diodeModelFor(part("BZT52C15", {}, "D2", "D_SOD-123"), "Z").model;
    expect(z.kind).toBe("zener");
    expect(z.bv).toBe(15);
    expect(diodeModelFor(part("BZX84C5V1", {}, "D2", "SOT-23"), "Z").model.bv).toBeCloseTo(5.1, 9);
    const tvs = diodeModelFor(part("SMBJ33A", {}, "D1", "D_SMB"), "T");
    expect(tvs.model.kind).toBe("tvs");
    expect(tvs.model.label).toContain("VRWM 33 V");
    expect(tvs.model.bv).toBeCloseTo(36.7, 1); // VBR(min) = 1.11 x VRWM
    expect(tvs.bidirectional).toBe(false);
    expect(diodeModelFor(part("SMBJ33CA", {}, "D1", "D_SMB"), "T").bidirectional).toBe(true);
  });

  test("MOSFET polarity auto-detection", () => {
    const q = (v: string) => mosfetModelFor(comp("Q1", "SOT-23", v, []), "M");
    for (const p of ["IRF4905", "AO3401A", "PMOS", "P-FET"]) expect(q(p).type).toBe("P");
    for (const n of ["IRL540N", "AO3400A", "2N7002", "NMOS", "N-FET"]) expect(q(n).type).toBe("N");
    const irf = q("IRF4905");
    expect(irf.vth).toBe(3);
    // Rds(on) at the rated Vgs reproduces the datasheet value
    expect(1 / (irf.kp * (irf.vgsRated - irf.vth))).toBeCloseTo(0.02, 6);
    expect(irf.vgsMax).toBe(20);
  });

  test("regulator recognition", () => {
    expect(ldoFixedVoltage("AMS1117-3.3")).toBeCloseTo(3.3, 9);
    expect(ldoFixedVoltage("AP2112K-3.3TRG1")).toBeCloseTo(3.3, 9);
    expect(ldoFixedVoltage("78M05")).toBe(5);
    const tps = regulatorSpecFor(comp("U1", "SOIC-8", "TPS5430DDA", []));
    expect(tps?.kind).toBe("buck");
    expect(tps && tps.kind === "buck" ? tps.vref : 0).toBe(1.221);
    const mp = regulatorSpecFor(comp("U5", "SOT-23-6", "MP1584EN", []));
    expect(mp && mp.kind === "buck" ? mp.vref : 0).toBe(0.8);
  });

  test("input source injection and ground mapping", () => {
    const c = buildCircuit(cleanBoard());
    expect(c.sources.map((s) => [s.net, s.volts, s.keyed])).toEqual([
      ["VBUS", 5, true],
      ["VIN24", 24, false],
    ]);
    expect(c.netToNode.get("GND")).toBe("0");
    // regulator outputs / downstream rails never get a source
    expect(c.sources.some((s) => ["24V", "5V", "3V3"].includes(s.net))).toBe(false);
  });

  test("deck is valid SPICE text (ASCII, one .end, all element kinds)", () => {
    const deck = emitDeck(buildCircuit(cleanBoard()));
    expect(/^[\x09\x0a\x20-\x7e]*$/.test(deck)).toBe(true);
    expect(deck.match(/^\.end$/gm)?.length).toBe(1);
    for (const re of [/^RR2 n_5v n_fb 31600$/m, /^MQ4 n_vin24_fused n_q4_g n_24v n_24v M_Q4/m, /^\.model D_D2 D\(.*BV=15 /m, /^BXU1 u1_int 0 V = /m, /^VIN_VIN24 n_vin24 0 DC 24$/m]) {
      expect(deck).toMatch(re);
    }
  });
});

describe("built-in MNA solver", () => {
  const tiny = (elements: Circuit["elements"], nodes: string[]): Circuit => ({
    ...buildCircuit({ components: [], nets: [] }),
    nodes,
    elements,
  });

  test("linear divider", () => {
    const c = tiny([
      { kind: "V", name: "V1", p: "a", n: "0", v: 10 },
      { kind: "R", name: "R1", a: "a", b: "b", r: 3000 },
      { kind: "R", name: "R2", a: "b", b: "0", r: 1000 },
    ], ["a", "b"]);
    const op = mnaOp(c, { name: "t" });
    expect(op.converged).toBe(true);
    expect(op.v.get("b")!).toBeCloseTo(2.5, 4); // 1 GΩ node leakage is intentional
  });

  test("diode + zener breakdown with Newton limiting from a cold start", () => {
    const z = diodeModelFor(part("BZT52C5V1", {}, "D1", "D_SOD-123"), "DZ").model;
    const c = tiny([
      { kind: "V", name: "V1", p: "a", n: "0", v: 24 },
      { kind: "R", name: "R1", a: "a", b: "k", r: 1000 },
      { kind: "D", name: "DZ", a: "0", k: "k", model: z },
    ], ["a", "k"]);
    const op = mnaOp(c, { name: "t" });
    expect(op.converged).toBe(true);
    expect(op.v.get("k")!).toBeGreaterThan(5.1);
    expect(op.v.get("k")!).toBeLessThan(5.6);
  });

  test("backward-Euler RC charge matches 1 - exp(-t/RC)", () => {
    const c = tiny([
      { kind: "V", name: "V1", p: "a", n: "0", v: 3.3, ramp: 1e-9 },
      { kind: "R", name: "R1", a: "a", b: "b", r: 10e3 },
      { kind: "C", name: "C1", a: "b", b: "0", c: 1e-6 },
    ], ["a", "b"]);
    const tr = mnaTran(c, 0.1, ["b"], 2000);
    expect(tr.ok).toBe(true);
    const k = tr.t.findIndex((t) => t >= 0.01);
    expect(tr.v.get("b")![k] / 3.3).toBeCloseTo(1 - Math.exp(-tr.t[k] / 0.01), 2);
  });
});

describe("clean 24 V -> 5 V -> 3.3 V design: all four checks PASS", async () => {
  const a = await analyzeBoard(cleanBoard(), MNA);
  test("operating point", () => {
    expect(a.nominal.op.converged).toBe(true);
    expect(railV(a, "24V")).toBeGreaterThan(23.9);
    expect(railV(a, "5V")).toBeCloseTo(5.0, 1); // 1.221 x (1 + 31.6k/10.2k) = 5.004
    expect(Math.abs(railV(a, "5V") - 5.004)).toBeLessThan(0.01);
    expect(Math.abs(railV(a, "3V3") - 3.3)).toBeLessThan(0.01);
    const led = a.nominal.ops.get("DD5")!;
    expect(led.i * 1e3).toBeGreaterThan(1.5);
    expect(led.i * 1e3).toBeLessThan(1.75); // ~1.6 mA through 1k from 3.3 V
    const r14 = a.nominal.ops.get("RR14")!;
    expect(r14.p * 1e3).toBeGreaterThan(2.4);
    expect(r14.p * 1e3).toBeLessThan(3.1); // ~3 mW
  });
  test("checks", () => {
    expect(a.checks.map((c) => c.status)).toEqual(["PASS", "PASS", "PASS", "PASS"]);
    expect(a.checks.flatMap((c) => c.findings).filter((f) => f.status === "FAIL" || f.status === "WARN")).toEqual([]);
  });
  test("-24 V reverse polarity is blocked by Q4; Zener clamps Vgs", () => {
    const rev = a.reverse.find((r) => r.name === "reverse VIN24")!;
    expect(rev.op.converged).toBe(true);
    for (const net of ["24V", "5V", "3V3"]) expect(rev.op.v.get(a.circuit.netToNode.get(net)!)!).toBeGreaterThan(-0.5);
    const f3 = a.checks[2].findings.find((f) => f.code === "spice.reverse_polarity" && f.status === "PASS")!;
    expect(f3.message).toContain("blocked by Q4");
    const vgs = a.nominal.ops.get("MQ4")!.vgs!;
    expect(vgs).toBeLessThan(-14);
    expect(vgs).toBeGreaterThan(-16);
  });
  test("EN RC release and gate drive via .tran", () => {
    const en = a.checks[3].findings.find((f) => f.code === "spice.rc_timing")!;
    expect(en.status).toBe("PASS");
    const t = /t\(0\.7 V\) = ([\d.]+) ms/.exec(en.message);
    expect(Number(t![1])).toBeCloseTo(10 * Math.log(1 / 0.3), 0); // 12.0 ms
    const q3 = a.checks[3].findings.find((f) => f.refdes === "Q3")!;
    expect(q3.status).toBe("PASS");
    expect(q3.message).toMatch(/rise \d+(\.\d+)? ns/);
  });
  test("drc/check emits no violations", async () => {
    const r = (await handleRpcRequest({ jsonrpc: "2.0", id: 1, method: "drc/check", params: { board: cleanBoard(), config: { backend: "mna" } } })) as { result: { violations: unknown[] } };
    expect(r.result.violations).toEqual([]);
  });
});

describe("broken designs are caught", () => {
  const errorsOf = async (b: ReturnType<typeof cleanBoard>) => {
    const a = await analyzeBoard(b, MNA);
    return { a, errs: a.checks.flatMap((c) => c.findings).filter((f) => f.status === "FAIL") };
  };

  test("1k 0805 on 24 V -> ~484 mW > 125 mW", async () => {
    const { a, errs } = await errorsOf(overstressedResistorBoard());
    const e = errs.find((f) => f.refdes === "R20")!;
    expect(e.code).toBe("spice.power_stress");
    const p = a.nominal.ops.get("RR20")!.p;
    expect(p * 1e3).toBeGreaterThan(470);
    expect(p * 1e3).toBeLessThan(495);
    expect(e.hint).toContain("2010 or larger"); // 0.483 W <= 80 % of 0.75 W
    expect(a.checks[0].status).toBe("FAIL");
  });

  test("FB 31.6k/20k -> 3.15 V on the 5V rail", async () => {
    const { a, errs } = await errorsOf(wrongFeedbackBoard());
    expect(Math.abs(railV(a, "5V") - 3.15)).toBeLessThan(0.01);
    const e = errs.find((f) => f.code === "spice.rail_regulation" && f.refdes === "U1")!;
    expect(e.message).toContain("3.15 V");
    expect(e.hint).toContain("R3 = 10.2");
    expect(a.checks[1].status).toBe("FAIL");
  });

  test("forward-biased shunt diode across 24 V -> short-circuit current", async () => {
    const { a, errs } = await errorsOf(shuntDiodeBoard());
    expect(errs.some((f) => f.code === "spice.short_circuit" && f.refdes === "D7")).toBe(true);
    expect(errs.some((f) => f.code === "spice.short_circuit" && f.net === "VIN24")).toBe(true);
    expect(a.nominal.ops.get("DD7")!.i).toBeGreaterThan(10);
  });

  test("bypassed reverse FET -> reverse-polarity fault", async () => {
    const { a, errs } = await errorsOf(bypassedReverseFetBoard());
    const e = errs.find((f) => f.code === "spice.reverse_polarity")!;
    expect(e.message).toContain("U1 VIN");
    expect(a.checks[2].status).toBe("FAIL");
  });

  test("missing gate Zener -> |Vgs| 24 V > 20 V", async () => {
    const { errs } = await errorsOf(missingZenerBoard());
    const e = errs.find((f) => f.code === "spice.vgs_max")!;
    expect(e.refdes).toBe("Q4");
    expect(e.message).toContain("24.00 V");
  });

  test("violations map FAIL -> error with spice: codes", async () => {
    const r = (await handleRpcRequest({ jsonrpc: "2.0", id: 2, method: "drc/check", params: { board: overstressedResistorBoard(), config: { backend: "mna" } } })) as {
      result: { violations: { severity: string; code: string; refdes?: string }[] };
    };
    expect(r.result.violations).toContainEqual(expect.objectContaining({ severity: "error", code: "spice:power_stress", refdes: "R20" }));
  });
});

describe("label-only values are reported, never guessed", () => {
  test("unknown critical FB resistors escalate to FAIL error; non-critical unknowns warn and SKIP", async () => {
    const a = await analyzeBoard(labelledBoard(), MNA);
    expect(a.circuit.unknownValues.map((u) => u.refdes).sort()).toEqual(["R1", "R14", "R2", "R3", "R6", "R8"]);
    const r = (await handleRpcRequest({ jsonrpc: "2.0", id: 3, method: "drc/check", params: { board: labelledBoard(), config: { backend: "mna" } } })) as {
      result: { violations: { severity: string; code: string; refdes?: string; message: string }[] };
    };
    // Critical FB divider resistors (R2/R3 on U1) MUST escalate to an error
    const errs = r.result.violations.filter((v) => v.severity === "error");
    expect(errs).toContainEqual(expect.objectContaining({ severity: "error", code: "spice:rail_regulation", refdes: "U1" }));
    const w = r.result.violations.find((v) => v.code === "spice:value_unknown")!;
    expect(w.message).toContain("R2 'FB TOP'");
    const u1 = a.checks[1].findings.find((f) => f.refdes === "U1")!;
    expect(u1.status).toBe("FAIL");
    expect(u1.message).toContain("FB TOP");
    // Non-critical unknown resistors (e.g. LED R14 only) produce warning + SKIP, no error
    const nonCritBoard = cleanBoard();
    const r14 = nonCritBoard.components.find((c) => c.refdes === "R14")!;
    r14.value = "LED R";
    const rNonCrit = (await handleRpcRequest({ jsonrpc: "2.0", id: 4, method: "drc/check", params: { board: nonCritBoard, config: { backend: "mna" } } })) as {
      result: { violations: { severity: string; code: string; message: string }[] };
    };
    expect(rNonCrit.result.violations.filter((v) => v.severity === "error")).toEqual([]);
    expect(rNonCrit.result.violations.some((v) => v.code === "spice:value_unknown")).toBe(true);
  });
});

describe("ngspice backend (stubbed binary)", () => {
  const dir = mkdtempSync(join(tmpdir(), "spice-stub-"));
  const stub = (name: string, body: string) => {
    const p = join(dir, name);
    writeFileSync(p, `#!/bin/sh\n${body}\n`);
    chmodSync(p, 0o755);
    return p;
  };
  // Echo every node of the deck (taken from its Rleak_ lines) like `print all` would.
  const echo = stub("ngspice-echo", `awk '/^Rleak_/ { printf "%s = 1.250000e+00\\n", $2 } END { print "vin_vin24#branch = -2.84e-02" }'`);
  const slow = stub("ngspice-slow", "cat >/dev/null; sleep 5");
  const fail = stub("ngspice-fail", "cat >/dev/null; echo 'Error: unknown subckt' 1>&2; exit 1");

  test("parse real .op / .tran output formats", () => {
    const op = parseNgspiceOp("Note: No compatibility mode selected!\n\nNo. of Data Rows : 1\nn_5v = 5.004020e+00\nv(n_fb) = 1.221000e+00\nvin_vin24#branch = -2.84160e-02\n");
    expect(op.get("n_5v")).toBeCloseTo(5.00402, 6);
    expect(op.get("n_fb")).toBeCloseTo(1.221, 6);
    expect(op.get("vin_vin24#branch")).toBeCloseTo(-0.028416, 7);
    const tr = parseNgspiceTran(
      "Index   time            v(n_en)\n--------\n0\t0.000000e+00\t0.000000e+00\t\n1\t1.000000e-03\t3.100000e-01\t\nIndex   time            v(n_en)\n1\t1.000000e-03\t3.100000e-01\n2\t2.000000e-03\t6.000000e-01\n",
      ["n_en"],
    );
    expect(tr.t).toEqual([0, 0.001, 0.002]);
    expect(tr.v.get("n_en")).toEqual([0, 0.31, 0.6]);
  });

  test("process plumbing: success, timeout, failure", async () => {
    const okRun = await runNgspice(echo, "Rleak_n_a n_a 0 1e9\n.end\n");
    expect(okRun.ok).toBe(true);
    expect(parseNgspiceOp(okRun.stdout).get("n_a")).toBe(1.25);
    const t0 = Date.now();
    const slowRun = await runNgspice(slow, "*\n.end\n", 300);
    expect(slowRun.ok).toBe(false);
    expect(slowRun.error).toContain("timed out");
    expect(Date.now() - t0).toBeLessThan(3000);
    const failRun = await runNgspice(fail, "*\n.end\n");
    expect(failRun.ok).toBe(false);
  });

  test("backend selection via env and graceful fallback to MNA", async () => {
    const circ = buildCircuit(cleanBoard());
    const be = chooseBackend(undefined, { TRACERA_SPICE_NGSPICE: echo });
    expect(be.kind).toBe("ngspice");
    const op = await operatingPoint(circ, { name: "nominal" }, be);
    expect(op.backend).toBe("ngspice");
    expect(op.v.get("n_5v")).toBe(1.25);
    const bad = await operatingPoint(circ, { name: "nominal" }, chooseBackend(undefined, { TRACERA_SPICE_NGSPICE: fail }));
    expect(bad.backend).toBe("mna");
    expect(bad.converged).toBe(true);
    expect(bad.notes.join(" ")).toContain("fell back to built-in MNA");
    expect(chooseBackend("mna", { TRACERA_SPICE_NGSPICE: echo }).kind).toBe("mna");
    expect(chooseBackend(undefined, { PATH: "/nonexistent" }).kind).toBe("mna");
  });
});

describe("JSON-RPC surface", () => {
  test("plugin/info matches tracera-plugin.json and --manifest", async () => {
    const manifest = JSON.parse(readFileSync(join(ROOT, "tracera-plugin.json"), "utf8"));
    const r = (await handleRpcRequest({ jsonrpc: "2.0", id: 1, method: "plugin/info" })) as { result: typeof PLUGIN_INFO };
    expect(r.result.name).toBe("spice");
    expect(r.result.capabilities).toEqual(manifest.capabilities);
    expect(r.result.export_formats).toEqual(manifest.export_formats);
    expect(r.result.drc_rules).toEqual(manifest.drc_rules);
    expect(manifest.permissions).toEqual({ network: false, fs: "none" });
    const proc = Bun.spawnSync(["bun", "run", "src/index.ts", "--manifest"], { cwd: ROOT });
    expect(JSON.parse(proc.stdout.toString())).toEqual(PLUGIN_INFO);
  });

  test("export/generate spice-report -> md + json + cir, deterministic", async () => {
    const req = { jsonrpc: "2.0", id: 7, method: "export/generate", params: { board: cleanBoard(), format: "spice-report", options: { backend: "mna" } } };
    const r1 = (await handleRpcRequest(req)) as { result: { files: { rel_path: string; content_b64: string }[] } };
    const r2 = (await handleRpcRequest(req)) as { result: { files: { rel_path: string; content_b64: string }[] } };
    expect(r1.result.files.map((f) => f.rel_path)).toEqual(["spice_report.md", "spice_report.json", "spice_netlist.cir"]);
    expect(r1).toEqual(r2);
    const text = (i: number) => Buffer.from(r1.result.files[i].content_b64, "base64").toString("utf8");
    const md = text(0);
    for (const s of ["## Check 1", "## Check 2", "## Check 3", "## Check 4", "| 5V | 5.004 V", "reverse VIN24"]) expect(md).toContain(s);
    const json = JSON.parse(text(1));
    expect(json.summary).toEqual({ check1: "PASS", check2: "PASS", check3: "PASS", check4: "PASS" });
    expect(json.violations).toEqual([]);
    const cir = text(2);
    expect(cir).toContain("* ==== nominal .op ====");
    expect(cir).toContain(".tran");
  });

  test("errors: bad format, missing board, unknown method, NDJSON parse error", async () => {
    const bad = (await handleRpcRequest({ jsonrpc: "2.0", id: 1, method: "export/generate", params: { board: cleanBoard(), format: "gerber" } })) as { error: { code: number } };
    expect(bad.error.code).toBe(-32602);
    const nob = (await handleRpcRequest({ jsonrpc: "2.0", id: 2, method: "drc/check", params: {} })) as { error: { code: number } };
    expect(nob.error.code).toBe(-32602);
    const unk = (await handleRpcRequest({ jsonrpc: "2.0", id: 3, method: "nope" })) as { error: { code: number } };
    expect(unk.error.code).toBe(-32601);
    expect(JSON.parse((await processNdjsonLine("{oops"))!).error.code).toBe(-32700);
  });

  test("stdio NDJSON server", async () => {
    const proc = Bun.spawn(["bun", "run", "src/index.ts"], { cwd: ROOT, stdin: "pipe", stdout: "pipe", env: { ...process.env, TRACERA_SPICE_BACKEND: "mna" } });
    const lines = [
      { jsonrpc: "2.0", id: 1, method: "ping" },
      { jsonrpc: "2.0", id: 2, method: "drc/check", params: { board: wrongFeedbackBoard(), config: {} } },
    ].map((x) => JSON.stringify(x) + "\n");
    proc.stdin.write(lines.join(""));
    proc.stdin.end();
    const out = (await new Response(proc.stdout).text()).trim().split("\n").map((l) => JSON.parse(l));
    expect(out[0]).toEqual({ jsonrpc: "2.0", id: 1, result: { ok: true } });
    expect(out[1].result.violations.some((v: { code: string }) => v.code === "spice:rail_regulation")).toBe(true);
  });
});

describe("source detection on real-board patterns", () => {
  test("clearance-class voltage on LED-strip outputs does not create an input source", () => {
    const b = cleanBoard();
    for (const n of b.nets!) if (n.name === "LED_R") n.class = { voltage_mv: 30000 };
    const c = buildCircuit(b);
    expect(c.sources.map((s) => s.net)).toEqual(["VBUS", "VIN24"]);
  });

  test("recognizes battery rail net names (VBAT, V_BAT, BATT, VBATT, 1S/2S/3S) and respects net class voltage", async () => {
    expect(netNameVoltage("VBAT")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("+VBAT")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("VBAT+")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("V_BAT")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("BATT")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("VBATT")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("VBAT_1S")).toBeCloseTo(3.7, 9);
    expect(netNameVoltage("VBAT_2S")).toBeCloseTo(7.4, 9);
    expect(netNameVoltage("VBAT_3S")).toBeCloseTo(11.1, 9);
    expect(netNameVoltage("BATT_4S")).toBeCloseTo(14.8, 9);
    expect(netNameVoltage("2S")).toBeCloseTo(7.4, 9);
    expect(netNameVoltage("3S_LIPO")).toBeCloseTo(11.1, 9);
    expect(netNameVoltage("VBAT_4V2")).toBeCloseTo(4.2, 9);

    // Battery sensing / status / unrelated signal nets must NOT be treated as voltage rails
    for (const nonRail of ["VBAT_SENSE", "VBAT_ADC", "VBAT_DIV", "BAT_NTC", "BAT_TEMP", "BATT_STAT", "VBAT_2S_ADC", "I2S_SCK", "SPI1_CS"]) {
      expect(netNameVoltage(nonRail)).toBeNull();
    }

    const mkBatteryBoard = (netName: string, netClass?: { voltage_mv?: number }, powerSource = false): BoardIr => ({
      components: [
        comp("BT1", "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", "LIPO_BAT", [
          ["1", netName],
          ["2", "GND"],
        ]),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", netName],
          ["2", "GND"],
          ["3", netName],
          ["5", "3V3"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [
        { name: netName, power_source: powerSource, ...(netClass ? { class: netClass } : {}) },
        { name: "3V3" },
        { name: "GND" },
      ],
    });

    // Default 1S LiPo (3.7 V) on VBAT, V_BAT, BATT, VBATT
    for (const rail of ["VBAT", "V_BAT", "BATT", "VBATT"]) {
      const c = buildCircuit(mkBatteryBoard(rail));
      expect(c.sources.map((s) => [s.net, s.volts])).toEqual([[rail, 3.7]]);
    }

    // Explicit cell-count net name (VBAT_2S -> 7.4 V, VBAT_3S -> 11.1 V)
    expect(buildCircuit(mkBatteryBoard("VBAT_2S")).sources.map((s) => [s.net, s.volts])).toEqual([["VBAT_2S", 7.4]]);
    expect(buildCircuit(mkBatteryBoard("VBAT_3S")).sources.map((s) => [s.net, s.volts])).toEqual([["VBAT_3S", 11.1]]);

    // Net voltage class overrides default 1S voltage when explicitly provided on VBAT
    const vbat2sClass = buildCircuit(mkBatteryBoard("VBAT", { voltage_mv: 7400 }));
    expect(vbat2sClass.sources.map((s) => [s.net, s.volts])).toEqual([["VBAT", 7.4]]);
    const vbatFullClass = buildCircuit(mkBatteryBoard("VBAT", { voltage_mv: 4200 }, true));
    expect(vbatFullClass.sources.map((s) => [s.net, s.volts])).toEqual([["VBAT", 4.2]]);

    // End-to-end 1S VBAT -> AP2112K-3.3 -> 3V3 simulation regulates cleanly
    const a = await analyzeBoard(mkBatteryBoard("VBAT"), MNA);
    expect(a.nominal.op.converged).toBe(true);
    expect(railV(a, "VBAT")).toBeCloseTo(3.7, 2);
    expect(railV(a, "3V3")).toBeCloseTo(3.3, 2);
    expect(a.checks[1].status).toBe("PASS");
  });
});

describe("non-convergence never reports clean pass / OK", () => {
  test("non-converging MNA operating point fails checks and emits error violation in drc/check", async () => {
    // Miswire buck FB top resistor R2 to 24V instead of 5V -> FB is independent of buck output -> singular MNA matrix!
    const b = cleanBoard();
    const r2 = b.components.find((c) => c.refdes === "R2")!;
    r2.pads[0].net = "24V";

    const a = await analyzeBoard(b, MNA);
    expect(a.nominal.op.converged).toBe(false);
    // Affected checks must FAIL (never silently PASS or SKIP!)
    expect(a.checks[0].status).toBe("FAIL");
    expect(a.checks[1].status).toBe("FAIL");
    expect(a.checks[2].status).toBe("FAIL");
    expect(a.checks[3].status).toBe("FAIL");
    // Q4 Vgs(max) must NEVER report PASS when nominal operating point did not converge
    expect(a.checks[2].findings.some((f) => f.refdes === "Q4" && f.status === "PASS")).toBe(false);

    // drc/check MUST return error-severity spice:convergence violation(s), never a clean pass
    const rpc = (await handleRpcRequest({
      jsonrpc: "2.0",
      id: 99,
      method: "drc/check",
      params: { board: b, config: { backend: "mna" } },
    })) as { result: { violations: { severity: string; code: string; message: string }[] } };
    const convErrors = rpc.result.violations.filter((v) => v.code === "spice:convergence" && v.severity === "error");
    expect(convErrors.length).toBeGreaterThan(0);

    // JSON report reflects non-convergence and error violations
    const report = JSON.parse(renderJson(a));
    expect(report.operating_points[0].converged).toBe(false);
    expect(report.summary.check1).toBe("FAIL");
    expect(report.summary.check2).toBe("FAIL");
    expect(report.summary.check3).toBe("FAIL");
    expect(report.violations.some((v: { severity: string; code: string }) => v.severity === "error" && v.code === "spice:convergence")).toBe(true);
  });

  test("violationsOf safety net emits error even if checks array has no convergence finding", async () => {
    const a = await analyzeBoard(cleanBoard(), MNA);
    const fakeFailedOp = {
      ...a,
      checks: [],
      nominal: { ...a.nominal, op: { ...a.nominal.op, converged: false, notes: ["singular matrix"] } },
    };
    const vOp = violationsOf(fakeFailedOp);
    expect(vOp).toContainEqual(expect.objectContaining({ severity: "error", code: "spice:convergence" }));

    const fakeFailedTran = {
      ...a,
      checks: [],
      trans: [{ ...a.trans[0], result: { ...a.trans[0].result, ok: false, notes: ["transient Newton failure"] } }],
    };
    const vTran = violationsOf(fakeFailedTran);
    expect(vTran).toContainEqual(expect.objectContaining({ severity: "error", code: "spice:convergence" }));
  });
});

describe("Round 1 adversarial hardening fixes (D2)", () => {
  test("P0: isolated AGND/PGND/VSS is NOT aliased to node 0 and emits spice.split_ground FAIL; 0R/ferrite/star-tie bond merges cleanly", async () => {
    // Disconnected AGND island
    const isolated: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", "5V"], ["2", "AGND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "GND" }, { name: "AGND" }],
    };
    const circIso = buildCircuit(isolated);
    expect(circIso.netToNode.get("GND")).toBe("0");
    expect(circIso.netToNode.get("AGND")).not.toBe("0");
    expect(circIso.isolatedGrounds).toEqual([{ net: "AGND", primary: "GND" }]);

    const aIso = await analyzeBoard(isolated, MNA);
    expect(aIso.checks[0].status).toBe("FAIL");
    expect(aIso.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.split_ground", net: "AGND" }),
    );
    expect(violationsOf(aIso)).toContainEqual(
      expect.objectContaining({ severity: "error", code: "spice:split_ground", net: "AGND" }),
    );

    // Bonded via 0R resistor -> merged cleanly into node 0
    const bonded0R: BoardIr = {
      components: [
        ...isolated.components,
        comp("R_TIE", "R_0603", "0R", [["1", "GND"], ["2", "AGND"]]),
      ],
      nets: isolated.nets,
    };
    const circ0R = buildCircuit(bonded0R);
    expect(circ0R.netToNode.get("AGND")).toBe("0");
    expect(circ0R.isolatedGrounds).toEqual([]);

    // Bonded via ferrite bead -> merged cleanly into node 0
    const bondedFb: BoardIr = {
      components: [
        ...isolated.components,
        comp("FB1", "L_0603", "600R@100MHz", [["1", "GND"], ["2", "AGND"]]),
      ],
      nets: isolated.nets,
    };
    expect(buildCircuit(bondedFb).netToNode.get("AGND")).toBe("0");
    expect(buildCircuit(bondedFb).isolatedGrounds).toEqual([]);

    // Bonded via star-tie / net-tie -> merged cleanly into node 0
    const bondedNt: BoardIr = {
      components: [
        ...isolated.components,
        comp("NT1", "NetTie-2_SMD", "NetTie", [["1", "GND"], ["2", "AGND"]]),
      ],
      nets: isolated.nets,
    };
    expect(buildCircuit(bondedNt).netToNode.get("AGND")).toBe("0");
    expect(buildCircuit(bondedNt).isolatedGrounds).toEqual([]);
  });

  test("P0: two power_source rails of different voltages bridged via 0R both instantiate and emit spice.rail_short FAIL", async () => {
    const shorted: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        comp("J2", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("R_SHORT", "R_0603", "0R", [["1", "12V"], ["2", "5V"]]),
      ],
      nets: [
        { name: "12V", power_source: true },
        { name: "5V", power_source: true },
        { name: "GND" },
      ],
    };
    const c = buildCircuit(shorted);
    expect(c.sources.map((s) => s.net).sort()).toEqual(["12V", "5V"]);
    expect(c.railShorts).toHaveLength(1);
    const a = await analyzeBoard(shorted, MNA);
    expect(a.checks[0].status).toBe("FAIL");
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.rail_short" }),
    );
    expect(violationsOf(a)).toContainEqual(
      expect.objectContaining({ severity: "error", code: "spice:rail_short" }),
    );
  });

  test("P0: backwards LED across 12 V (bv = 5 V) emits hard FAIL instead of INFO", async () => {
    const revLed: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", "12V"], ["2", "LED_K"]]),
        // Backwards: K on high side (LED_K), A on GND!
        comp("D1", "LED_0603", "RED", [["1", "LED_K"], ["2", "GND"]], { K: ["1"], A: ["2"] }),
      ],
      nets: [{ name: "12V", power_source: true }, { name: "LED_K" }, { name: "GND" }],
    };
    const a = await analyzeBoard(revLed, MNA);
    const ledFinding = a.checks[0].findings.find((f) => f.refdes === "D1" && f.code === "spice.led_current")!;
    expect(ledFinding.status).toBe("FAIL");
    expect(ledFinding.message).toMatch(/reverse breakdown/i);
  });

  test("P0: regulator vinMaxV and iOutMaxA emit hard FAIL for both LDO and buck", async () => {
    // AP2112K (6 V / 0.6 A) fed from 12 V -> vin > vinMaxV FAIL
    const overVoltLdo: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "12V", "pwr_in"], ["2", "GND"], ["3", "12V"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [{ name: "12V", power_source: true }, { name: "3V3" }, { name: "GND" }],
    };
    const aLdoV = await analyzeBoard(overVoltLdo, MNA);
    expect(aLdoV.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "U1", message: expect.stringMatching(/exceeds max input voltage rating 6\.00 V/i) }),
    );

    // XC6206 (6 V / 0.25 A) loaded at ~0.33 A (10 Ω on 3.3 V) -> iOut > iOutMaxA FAIL
    const overCurrLdo: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("U1", "SOT-23-3", "XC6206P332MR", [
          ["1", "GND"], ["2", "3V3", "pwr_out"], ["3", "5V", "pwr_in"],
        ], { GND: ["1"], VOUT: ["2"], VIN: ["3"] }),
        comp("R1", "R_2512", "10R", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "3V3" }, { name: "GND" }],
    };
    const aLdoI = await analyzeBoard(overCurrLdo, MNA);
    expect(aLdoI.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "U1", message: expect.stringMatching(/exceeds max output current rating/i) }),
    );

    // MP1584 buck (28 V / 3.0 A) fed from 36 V -> vin > vinMaxV FAIL
    const overVoltBuck: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "36V IN", [["1", "36V"], ["2", "GND"]]),
        comp("U1", "SOIC-8", "MP1584EN", [
          ["1", "PH"], ["4", "FB"], ["5", "GND"], ["7", "36V", "pwr_in"],
        ], { SW: ["1"], FB: ["4"], GND: ["5"], VIN: ["7"] }),
        comp("L1", "L_1210", "22uH", [["1", "PH"], ["2", "5V"]]),
        comp("R1", "R_0603", "52.5k", [["1", "5V"], ["2", "FB"]]),
        comp("R2", "R_0603", "10k", [["1", "FB"], ["2", "GND"]]),
        comp("R3", "R_0603", "1k", [["1", "5V"], ["2", "GND"]]),
      ],
      nets: [{ name: "36V", power_source: true }, { name: "PH" }, { name: "FB" }, { name: "5V" }, { name: "GND" }],
    };
    const aBuckV = await analyzeBoard(overVoltBuck, MNA);
    expect(aBuckV.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "U1", message: expect.stringMatching(/exceeds max input voltage rating 28\.00 V/i) }),
    );

    // TPS5430 buck (36 V / 3.0 A) loaded at ~4.0 A (1.25 Ω on 5 V) -> iOut > iOutMaxA FAIL
    const overCurrBuck: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "24V IN", [["1", "24V"], ["2", "GND"]]),
        comp("U1", "SOIC-8", "TPS5430DDA", [
          ["4", "FB"], ["6", "GND"], ["7", "24V", "pwr_in"], ["8", "PH"],
        ], { VSENSE: ["4"], GND: ["6"], VIN: ["7"], PH: ["8"] }),
        comp("L1", "L_1210", "22uH", [["1", "PH"], ["2", "5V"]]),
        comp("R1", "R_0603", "31.6k", [["1", "5V"], ["2", "FB"]]),
        comp("R2", "R_0603", "10.2k", [["1", "FB"], ["2", "GND"]]),
        comp("R3", "R_2512", "1.25R", [["1", "5V"], ["2", "GND"]], {}, { power_rating_mw: 50000 }),
      ],
      nets: [{ name: "24V", power_source: true }, { name: "PH" }, { name: "FB" }, { name: "5V" }, { name: "GND" }],
    };
    const aBuckI = await analyzeBoard(overCurrBuck, MNA);
    expect(aBuckI.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "U1", message: expect.stringMatching(/exceeds max output current rating 3\.0/i) }),
    );
  });

  test("P0: dynamic short-circuit threshold (USB 3 A, net class current_ma, >50 W undeclared rail power)", async () => {
    // USB 5 V drawing 4 A (> 3 A USB limit, previously missed by hardcoded 10 A)
    const usbOver: BoardIr = {
      components: [
        comp("J1", "USB_C_Receptacle", "USB-C", [["A4", "VBUS"], ["A1", "GND"]]),
        comp("R1", "R_2512", "1.25R", [["1", "VBUS"], ["2", "GND"]], {}, { power_rating_mw: 50000 }),
      ],
      nets: [{ name: "VBUS", power_source: true }, { name: "GND" }],
    };
    const aUsb = await analyzeBoard(usbOver, MNA);
    expect(aUsb.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.short_circuit", net: "VBUS" }),
    );

    // 24 V rail drawing 3 A = 72 W (> 50 W undeclared rail power, previously missed by hardcoded 10 A)
    const highPower: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "24V IN", [["1", "24V"], ["2", "GND"]]),
        comp("R1", "R_2512", "8R", [["1", "24V"], ["2", "GND"]], {}, { power_rating_mw: 100000 }),
      ],
      nets: [{ name: "24V", power_source: true }, { name: "GND" }],
    };
    const aPow = await analyzeBoard(highPower, MNA);
    expect(aPow.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.short_circuit", net: "24V", message: expect.stringMatching(/50 W/) }),
    );

    // Same 24 V rail declaring class.current_ma = 5000 (5 A -> 7.5 A / 180 W budget) is allowed
    const highPowerDeclared: BoardIr = {
      ...highPower,
      nets: [{ name: "24V", power_source: true, class: { current_ma: 5000 } }, { name: "GND" }],
    };
    const aDecl = await analyzeBoard(highPowerDeclared, MNA);
    expect(aDecl.checks[0].findings.some((f) => f.code === "spice.short_circuit")).toBe(false);
  });

  test("P1: floating non-GROUND_RE ground net (GMD typo tied only via GLEAK) emits spice.floating_ground FAIL", async () => {
    const typoGnd: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GMD"]]),
        comp("R1", "R_0603", "1k", [["1", "5V"], ["2", "PLED"]]),
        comp("D1", "LED_0603", "GREEN", [["1", "GMD"], ["2", "PLED"]], { K: ["1"], A: ["2"] }),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "PLED" }, { name: "GMD" }],
    };
    const a = await analyzeBoard(typoGnd, MNA);
    expect(a.checks[0].status).toBe("FAIL");
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.floating_ground", net: "GMD" }),
    );
  });

  test("P1: unknown-package resistor dissipating > 1 W escalates to FAIL error", async () => {
    const hotUnknown: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        // Custom footprint with no SMD size token and no power_rating_mw: 12^2 / 100 = 1.44 W > 1 W
        comp("R1", "R_Custom_Unknown", "100R", [["1", "12V"], ["2", "GND"]]),
      ],
      nets: [{ name: "12V", power_source: true }, { name: "GND" }],
    };
    const a = await analyzeBoard(hotUnknown, MNA);
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "R1" }),
    );
  });

  test("P1: miswired rTop not connected to railNet emits spice.rail_regulation FAIL", async () => {
    // MP1584EN buck with R1 (rTop) mistakenly wired to 12V (VIN) instead of 5V (railNet)
    const miswiredTop: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        comp("U1", "SOIC-8", "MP1584EN", [
          ["1", "PH"], ["4", "FB"], ["5", "GND"], ["7", "12V", "pwr_in"],
        ], { SW: ["1"], FB: ["4"], GND: ["5"], VIN: ["7"] }),
        comp("L1", "L_1210", "22uH", [["1", "PH"], ["2", "5V"]]),
        comp("R1", "R_0603", "52.5k", [["1", "12V"], ["2", "FB"]]),
        comp("R2", "R_0603", "10k", [["1", "FB"], ["2", "GND"]]),
        comp("R3", "R_0603", "1k", [["1", "5V"], ["2", "GND"]]),
      ],
      nets: [{ name: "12V", power_source: true }, { name: "PH" }, { name: "FB" }, { name: "5V" }, { name: "GND" }],
    };
    const a = await analyzeBoard(miswiredTop, MNA);
    expect(a.checks[1].status).toBe("FAIL");
    expect(a.checks[1].findings).toContainEqual(
      expect.objectContaining({
        status: "FAIL",
        code: "spice.rail_regulation",
        refdes: "U1",
        message: expect.stringMatching(/R1 connects to '12V' instead of output rail '5V'/i),
      }),
    );
  });

  test("P1: broadened D* LED detection recognizes color keywords on 0402/0603/0805 diodes", () => {
    for (const [fp, val, expectedVf] of [
      ["D_0402", "RED", 2.0],
      ["D_0603", "GREEN", 2.0],
      ["0805", "YELLOW", 2.0],
      ["D_0603", "AMBER", 2.0],
      ["D_0402", "BLUE", 3.0],
      ["0603", "WHITE", 3.0],
    ] as const) {
      const { model } = diodeModelFor(comp("D1", fp, val, [["1", "A"], ["2", "K"]]), "D_D1");
      expect(model.kind).toBe("led");
      expect(model.vfNom).toBe(expectedVf);
    }
    // Non-LED 0603 switching diode stays silicon rectifier
    expect(diodeModelFor(comp("D2", "D_0603", "1N4148", [["1", "A"], ["2", "K"]]), "D_D2").model.kind).toBe("si");
  });

  test("P1: TerminalBlock_2P with 'USB' in value is NOT treated as keyed and fails reverse-polarity check", async () => {
    const fakeKeyed: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P_5.08mm", "USB 5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "5V", "pwr_in"], ["2", "GND"], ["3", "5V"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "3V3" }, { name: "GND" }],
    };
    const c = buildCircuit(fakeKeyed);
    expect(c.sources[0].keyed).toBe(false);
    const a = await analyzeBoard(fakeKeyed, MNA);
    expect(a.checks[2].status).toBe("FAIL");
    expect(a.checks[2].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.reverse_polarity" }),
    );
  });

  test("P1: mustProtect in reverse-polarity check covers all ICs with pwr_in/voltage_rating_mv including DRV8833", async () => {
    const drvBoard: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P_5.08mm", "12V MOTOR", [["1", "VM"], ["2", "GND"]]),
        comp(
          "U1",
          "HTSSOP-16-1EP",
          "DRV8833",
          [
            ["12", "VM", "pwr_in"],
            ["13", "GND", "pwr_in"],
            ["2", "OUT1", "out"],
          ],
          { VM: ["12"], GND: ["13"], AOUT1: ["2"] },
          { mpn: "DRV8833PWPR", voltage_rating_mv: 10800 },
        ),
      ],
      nets: [{ name: "VM", power_source: true, class: { voltage_mv: 9000 } }, { name: "GND" }, { name: "OUT1" }],
    };
    const a = await analyzeBoard(drvBoard, MNA);
    expect(a.checks[2].status).toBe("FAIL");
    expect(a.checks[2].findings).toContainEqual(
      expect.objectContaining({
        status: "FAIL",
        code: "spice.reverse_polarity",
        message: expect.stringMatching(/U1 VM/),
      }),
    );
  });
});

describe("Round 2 adversarial hardening fixes (R2-D1 - spice)", () => {
  test("R2-D1: only <= 0.5 Ω jumpers/beads/ties bond to ideal node 0; 10 Ω bond is simulated directly and never bonds transitively through signal nets", async () => {
    // 1. Direct 10 Ω resistor between GND and AGND -> AGND stays on its own node (NOT node 0) and voltage drop / power are simulated directly!
    const r10Board: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "10V IN", [["1", "10V"], ["2", "GND"]]),
        comp("R_LOAD", "R_2512", "10R", [["1", "10V"], ["2", "AGND"]], {}, { power_rating_mw: 10000 }),
        comp("R_BOND", "R_0603", "10R", [["1", "AGND"], ["2", "GND"]]),
      ],
      nets: [{ name: "10V", power_source: true }, { name: "AGND" }, { name: "GND" }],
    };
    const circR10 = buildCircuit(r10Board);
    expect(circR10.netToNode.get("GND")).toBe("0");
    expect(circR10.netToNode.get("AGND")).not.toBe("0");
    const aR10 = await analyzeBoard(r10Board, MNA);
    // 10 V across 10 Ω + 10 Ω -> V(AGND) = 5.0 V, R_BOND dissipates 2.5 W > 0.1 W (0603) -> FAIL!
    expect(railV(aR10, "AGND")).toBeCloseTo(5.0, 2);
    expect(aR10.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.power_stress", refdes: "R_BOND" }),
    );

    // 2. <= 0.5 Ω resistor (0.5R) directly between GND and AGND IS treated as an ideal node-0 bond
    const r05Board: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("R_LOAD", "R_0603", "1k", [["1", "5V"], ["2", "AGND"]]),
        comp("R_TIE", "R_0603", "0R5", [["1", "AGND"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "AGND" }, { name: "GND" }],
    };
    expect(buildCircuit(r05Board).netToNode.get("AGND")).toBe("0");

    // 3. Transitive non-ground signal net (GND --10Ω--> SIG --10Ω--> AGND and even GND --0R--> SIG --0R--> AGND) MUST NOT bond AGND to node 0!
    for (const val of ["10R", "0R"]) {
      const transitiveBoard: BoardIr = {
        components: [
          comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
          comp("R1", "R_0603", val, [["1", "GND"], ["2", "SIG"]]),
          comp("R2", "R_0603", val, [["1", "SIG"], ["2", "AGND"]]),
          comp("R3", "R_0603", "1k", [["1", "5V"], ["2", "AGND"]]),
        ],
        nets: [{ name: "5V", power_source: true }, { name: "SIG" }, { name: "AGND" }, { name: "GND" }],
      };
      const circTrans = buildCircuit(transitiveBoard);
      expect(circTrans.netToNode.get("AGND")).not.toBe("0");
      expect(circTrans.isolatedGrounds).toEqual([{ net: "AGND", primary: "GND" }]);
      const aTrans = await analyzeBoard(transitiveBoard, MNA);
      expect(aTrans.checks[0].findings).toContainEqual(
        expect.objectContaining({ status: "FAIL", code: "spice.split_ground", net: "AGND" }),
      );
    }
  });

  test("R2-D1: looksLikeGroundTypo catches GNDA1, AGND1, DGND1, PGND1, GMD and flags unbonded ones", async () => {
    for (const bad of ["GNDA1", "AGND1", "DGND1", "PGND1", "SGND2", "AGND_1", "GNDD2", "GMD", "AGMD", "GRND1", "AVSS1"]) {
      expect(looksLikeGroundTypo(bad)).toBe(true);
    }
    for (const ok of ["GND", "AGND", "DGND", "PGND", "5V", "3V3", "SIG_A", "SPI_CLK", "GRD"]) {
      expect(looksLikeGroundTypo(ok)).toBe(false);
    }
    const board: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", "5V"], ["2", "AGND1"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "GND" }, { name: "AGND1" }],
    };
    const a = await analyzeBoard(board, MNA);
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.floating_ground", net: "AGND1" }),
    );
  });

  test("R2-D1: railShorts detects low-Z shorts between two distinct regulator output rails (5V LDO <-> 3V3 LDO via 0R)", async () => {
    const shortedRegs: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "12V IN", [["1", "12V"], ["2", "GND"]]),
        comp("U1", "SOT-223", "AMS1117-5.0", [
          ["1", "GND"], ["2", "5V", "pwr_out"], ["3", "12V", "pwr_in"],
        ], { GND: ["1"], VOUT: ["2"], VIN: ["3"] }),
        comp("U2", "SOT-223", "AMS1117-3.3", [
          ["1", "GND"], ["2", "3V3", "pwr_out"], ["3", "12V", "pwr_in"],
        ], { GND: ["1"], VOUT: ["2"], VIN: ["3"] }),
        comp("R_SHORT", "R_0603", "0R", [["1", "5V"], ["2", "3V3"]]),
      ],
      nets: [{ name: "12V", power_source: true }, { name: "5V" }, { name: "3V3" }, { name: "GND" }],
    };
    const circ = buildCircuit(shortedRegs);
    expect(circ.railShorts).toContainEqual({ netA: "3V3", voltsA: 3.3, netB: "5V", voltsB: 5 });
    const a = await analyzeBoard(shortedRegs, MNA);
    expect(a.checks[0].status).toBe("FAIL");
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "FAIL", code: "spice.rail_short" }),
    );
    expect(violationsOf(a)).toContainEqual(
      expect.objectContaining({ severity: "error", code: "spice:rail_short" }),
    );
  });

  test("R2-D1: regulatorSpecFor matches REG_A, VR_MAIN, PS_5V, U_LDO refdes patterns", () => {
    for (const ref of ["REG_A", "VR_MAIN", "PS_5V", "U_LDO", "IC_REG", "REG", "VR1", "U1"]) {
      const spec = regulatorSpecFor(comp(ref, "SOT-223", "AMS1117-3.3", []));
      expect(spec).not.toBeNull();
      expect(spec?.kind).toBe("ldo");
    }
    // Non-regulator prefixes still rejected
    for (const bad of ["R1", "USB1", "PSW1", "VREF1", "RES_A"]) {
      expect(regulatorSpecFor(comp(bad, "SOT-223", "AMS1117-3.3", []))).toBeNull();
    }
  });

  test("R2-D1: SMD LED MPN prefixes detected AND KiCad IPC-7351 2-pin diode/LED footprints map 1=Cathode, 2=Anode", async () => {
    // Common SMD LED MPN prefixes
    for (const mpn of ["LTST-C190KRKT", "QTLP690C", "SML-D12U1WT86", "KPT-2012CGCK", "KP-2012SRC", "APTD2012SEC", "WS2812B"]) {
      const { model } = diodeModelFor(comp("D1", "D_0603", mpn, [["1", "GND"], ["2", "PLED"]], {}, { mpn }), "D_D1");
      expect(model.kind).toBe("led");
    }
    // TVS SMLJ15A must NOT be misclassified as SML- LED
    expect(diodeModelFor(comp("D2", "D_SMC", "SMLJ15A", [["1", "A"], ["2", "B"]]), "D_D2").model.kind).toBe("tvs");

    // KiCad IPC-7351 2-pin LED_0603 with NO pin aliases: pad "1" = Cathode (GND), pad "2" = Anode (PLED -> R1 -> 5V)
    const kicadLedBoard: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", "5V"], ["2", "PLED"]]),
        comp("D1", "LED_0603_1608Metric", "LTST-C190KRKT", [["1", "GND"], ["2", "PLED"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "PLED" }, { name: "GND" }],
    };
    const cLed = buildCircuit(kicadLedBoard);
    const d1Part = cLed.parts.get("D1")!;
    expect(d1Part.role).toBe("led");
    expect(d1Part.nets).toEqual({ a: "PLED", k: "GND" });
    const aLed = await analyzeBoard(kicadLedBoard, MNA);
    const ledFind = aLed.checks[0].findings.find((f) => f.refdes === "D1" && f.code === "spice.led_current")!;
    expect(ledFind.status).toBe("PASS");

    // KiCad IPC-7351 2-pin D_SMA with NO pin aliases: pad "1" = Cathode (5V), pad "2" = Anode (GND) -> reverse biased (blocking, NOT shorted!)
    const kicadDiodeBoard: BoardIr = {
      components: [
        comp("J1", "TerminalBlock_2P", "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("D1", "Diode_SMD:D_SMA", "SS34", [["1", "5V"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "GND" }],
    };
    const cDio = buildCircuit(kicadDiodeBoard);
    expect(cDio.parts.get("D1")!.nets).toEqual({ a: "GND", k: "5V" });
    const aDio = await analyzeBoard(kicadDiodeBoard, MNA);
    expect(aDio.checks[0].findings.some((f) => f.code === "spice.short_circuit")).toBe(false);
  });

  test("R2-D1: connectorKeyed rejects unkeyed blocks/2-pin headers containing USB (e.g. My_USB_2Pin_Block)", async () => {
    for (const fp of ["My_USB_2Pin_Block", "USB_2P_Header", "Power_USB_Block", "Conn_USB_2Pin"]) {
      const board: BoardIr = {
        components: [
          comp("J1", fp, "USB 5V", [["1", "5V"], ["2", "GND"]]),
          comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
            ["1", "5V", "pwr_in"], ["2", "GND"], ["3", "5V"], ["5", "3V3", "pwr_out"],
          ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
          comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
        ],
        nets: [{ name: "5V", power_source: true }, { name: "3V3" }, { name: "GND" }],
      };
      const circ = buildCircuit(board);
      expect(circ.sources[0].keyed).toBe(false);
      const a = await analyzeBoard(board, MNA);
      expect(a.checks[2].status).toBe("FAIL");
    }
    // Genuine USB-C receptacle remains keyed
    const usbcBoard: BoardIr = {
      components: [
        comp("J1", "USB_C_Receptacle_16P", "USB-C", [["A4", "VBUS"], ["A1", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", "VBUS"], ["2", "GND"]]),
      ],
      nets: [{ name: "VBUS", power_source: true }, { name: "GND" }],
    };
    expect(buildCircuit(usbcBoard).sources[0].keyed).toBe(true);
  });
});

describe("Round 4 adversarial hardening fixes (R4-D - spice)", () => {
  test("R4-B P1 #1: series Schottky (SS34) protects 24V from reversed 24V_IN without leakage false FAIL, and downstream J_RGB is not promoted to an independent input source", async () => {
    const makeBoard = (reversedDiode: boolean): BoardIr => ({
      components: [
        comp("J_PWR", "TerminalBlock_2P_5.08mm", "24V IN", [["1", "24V_IN"], ["2", "GND"]]),
        comp("D_REV", "SMB", "SS34", reversedDiode ? [["1", "24V_IN"], ["2", "24V"]] : [["1", "24V"], ["2", "24V_IN"]], {
          K: ["1"],
          A: ["2"],
        }),
        // Output connector on protected 24V rail (must NOT be treated as an independent reverse-polarity input)
        comp("J_RGB", "TerminalBlock_4P_5.08mm", "4-pin Header", [["1", "24V"], ["2", "GND"], ["3", "CH_R"], ["4", "CH_G"]]),
        // Buck regulator on protected 24V rail with no extra load resistor on 24V
        comp("U1", "SOIC-8-1EP", "TPS5430DDAR", [
          ["4", "FB"], ["6", "GND"], ["7", "24V", "pwr_in"], ["8", "SW", "pwr_out"],
        ], { VSENSE: ["4"], GND: ["6"], VIN: ["7"], PH: ["8"] }),
        comp("L1", "IND_0630", "22uH", [["1", "SW"], ["2", "5V"]]),
        comp("R_FB1", "R_0603", "31.6k", [["1", "5V"], ["2", "FB"]]),
        comp("R_FB2", "R_0603", "10.2k", [["1", "FB"], ["2", "GND"]]),
        comp("R_LOAD5", "R_0603", "1k", [["1", "5V"], ["2", "GND"]]),
      ],
      nets: [
        { name: "24V_IN", power_source: true },
        { name: "24V", power_source: true },
        { name: "SW" },
        { name: "5V" },
        { name: "FB" },
        { name: "CH_R" },
        { name: "CH_G" },
        { name: "GND" },
      ],
    });

    // Properly oriented series SS34: only 24V_IN is an input source, reverse polarity PASSES with zero violations
    const clean = makeBoard(false);
    const circClean = buildCircuit(clean);
    expect(circClean.sources.map((s) => s.net)).toEqual(["24V_IN"]);
    const aClean = await analyzeBoard(clean, MNA);
    expect(aClean.checks[2].status).toBe("PASS");
    expect(aClean.checks[2].findings).toContainEqual(
      expect.objectContaining({ status: "PASS", code: "spice.reverse_polarity", message: expect.stringMatching(/blocked by D_REV/) }),
    );
    expect(violationsOf(aClean)).toEqual([]);

    // Backwards diode: conducts in reverse -> MUST still FAIL reverse polarity!
    const broken = makeBoard(true);
    const aBroken = await analyzeBoard(broken, MNA);
    expect(aBroken.checks[2].status).toBe("FAIL");
    expect(violationsOf(aBroken)).toContainEqual(
      expect.objectContaining({ severity: "error", code: "spice:reverse_polarity" }),
    );
  });

  test("R4-B P1 #2: EN tied directly to regulated buck output rail (5V) does not emit bogus spice:rc_timing WARN, while real passive EN pull-up still warns", async () => {
    const board: BoardIr = {
      components: [
        comp("J1", "USB_C_Receptacle_16P", "USB-C", [["A4", "12V"], ["A1", "GND"]]),
        comp("U1", "SOIC-8-1EP", "TPS5430DDAR", [
          ["4", "FB"], ["6", "GND"], ["7", "12V", "pwr_in"], ["8", "SW", "pwr_out"],
        ], { VSENSE: ["4"], GND: ["6"], VIN: ["7"], PH: ["8"] }),
        comp("L1", "IND_0630", "22uH", [["1", "SW"], ["2", "5V"]]),
        comp("R_FB1", "R_0603", "31.6k", [["1", "5V"], ["2", "FB"]]),
        comp("R_FB2", "R_0603", "10.2k", [["1", "FB"], ["2", "GND"]]),
        // U3.EN tied directly to actively regulated 5V output rail (no delay cap on 5V)
        comp("U3", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "5V", "pwr_in"], ["2", "GND"], ["3", "5V", "in"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R_LOAD3", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [
        { name: "12V", power_source: true },
        { name: "SW" },
        { name: "5V" },
        { name: "FB" },
        { name: "3V3" },
        { name: "GND" },
      ],
    };

    const a = await analyzeBoard(board, MNA);
    expect(a.checks[3].findings.some((f) => f.code === "spice.rc_timing" && (f.status === "WARN" || f.status === "FAIL"))).toBe(false);
    expect(violationsOf(a)).toEqual([]);

    // Adding a real passive MCU_EN pull-up without a delay cap MUST still emit spice:rc_timing WARN
    const withPassiveEn: BoardIr = {
      components: [
        ...board.components,
        comp("U4", "ESP32-S3-WROOM-1", "ESP32-S3", [
          ["1", "GND"], ["2", "3V3", "pwr_in"], ["3", "MCU_EN", "in"],
        ], { GND: ["1"], "3V3": ["2"], EN: ["3"] }),
        comp("R_PU", "R_0603", "10k", [["1", "3V3"], ["2", "MCU_EN"]]),
      ],
      nets: [...board.nets!, { name: "MCU_EN" }],
    };
    const a2 = await analyzeBoard(withPassiveEn, MNA);
    expect(a2.checks[3].findings).toContainEqual(
      expect.objectContaining({ status: "WARN", code: "spice.rc_timing", net: "MCU_EN" }),
    );
  });

  test("R4-B P1 #3: galvanically isolated grounds (HV_GND, ISO_GND, etc.) are INFO-only and isolated USB domain stays powered for rail_regulation", async () => {
    for (const iso of ["HV_GND", "ISO_GND", "GND_ISO", "SEC_GND", "PRI_GND", "GND_HV", "GND_PRI", "GND_SEC", "AGND_ISO", "PGND_ISO"]) {
      expect(isIsolatedGroundNet(iso)).toBe(true);
      expect(looksLikeGroundTypo(iso)).toBe(false);
    }
    // Genuine ground typos remain flagged
    for (const typo of ["GMD", "AGND1", "GNDA1", "MOTOR_GND"]) {
      expect(isIsolatedGroundNet(typo)).toBe(false);
      expect(looksLikeGroundTypo(typo)).toBe(true);
    }

    const isoBoard: BoardIr = {
      components: [
        // Isolated HV domain (unkeyed terminal block)
        comp("J_HV", "TerminalBlock_2P_5.08mm", "48V HV", [["1", "HV_LINE"], ["2", "HV_GND"]]),
        comp("R_HV", "R_0805", "100k", [["1", "HV_LINE"], ["2", "HV_GND"]]),
        // Galvanically isolated USB-C logic domain (keyed USB-C -> AP2112K -> 3V3)
        comp("J_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", [["A4B9", "VBUS"], ["A1B12", "GND"]]),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "VBUS", "pwr_in"], ["2", "GND"], ["3", "VBUS", "in"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R_3V3", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [
        { name: "HV_LINE", power_source: true, class: { voltage_mv: 48_000 } },
        { name: "HV_GND" },
        { name: "VBUS", power_source: true },
        { name: "3V3" },
        { name: "GND" },
      ],
    };

    const circ = buildCircuit(isoBoard);
    expect(circ.floatingGrounds).toEqual([]);
    expect(circ.intentionalIsolatedGrounds).toEqual(["HV_GND"]);

    const a = await analyzeBoard(isoBoard, MNA);
    expect(a.nominal.op.converged).toBe(true);
    // Isolated USB domain stayed ON during nominal .op -> 3V3 regulates cleanly at 3.30 V
    expect(railV(a, "VBUS")).toBeCloseTo(5.0, 2);
    expect(railV(a, "3V3")).toBeCloseTo(3.3, 2);
    expect(a.checks[0].findings).toContainEqual(
      expect.objectContaining({ status: "INFO", code: "spice.isolated_ground", net: "HV_GND" }),
    );
    expect(a.checks[0].findings.some((f) => f.code === "spice.floating_ground")).toBe(false);
    expect(a.checks[1].status).toBe("PASS");
    expect(a.checks[1].findings).toContainEqual(
      expect.objectContaining({ status: "PASS", code: "spice.rail_regulation", refdes: "U1" }),
    );
    expect(violationsOf(a)).toEqual([]);
  });

  test("R5-B P1-1: 2x1 panelized 6L board extracts canonical tile P1x1 and produces identical PASS results to unpanelized board", async () => {
    const singleTile: BoardIr = {
      ir_version: 1,
      components: [
        comp("J_HV", "TerminalBlock_2P_5.08mm", "48V HV", [["1", "HV_LINE"], ["2", "HV_GND"]]),
        comp("R_HV", "R_0805", "100k", [["1", "HV_LINE"], ["2", "HV_GND"]]),
        comp("J_USB", "USB_C_Receptacle_HRO_TYPE-C-31-M-12", "USB-C", [["A4B9", "VBUS"], ["A1B12", "GND"]]),
        comp("U_LDO", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "VBUS", "pwr_in"], ["2", "GND"], ["3", "VBUS", "in"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("C_BGA1", "C_0402", "100nF", [["1", "3V3"], ["2", "GND"]]),
        comp("R_3V3", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [
        { name: "HV_LINE", power_source: true, class: { voltage_mv: 48_000 } },
        { name: "HV_GND" },
        { name: "VBUS", power_source: true },
        { name: "3V3" },
        { name: "GND" },
      ],
    };

    const panelize = (b: BoardIr, cols: number, rows: number): BoardIr => {
      const components: ComponentIr[] = [];
      const nets: NonNullable<BoardIr["nets"]> = [];
      for (let r = 1; r <= rows; r++) {
        for (let c = 1; c <= cols; c++) {
          const pfx = `P${c}x${r}_`;
          for (const cp of b.components) {
            components.push({
              ...cp,
              refdes: `${pfx}${cp.refdes}`,
              pads: cp.pads.map((pd) => ({ ...pd, net: pd.net ? `${pfx}${pd.net}` : pd.net })),
            });
          }
          for (const n of b.nets ?? []) {
            nets.push({
              ...n,
              name: `${pfx}${n.name}`,
              ...(n.pads ? { pads: n.pads.map((pr) => ({ ...pr, refdes: `${pfx}${pr.refdes}` })) } : {}),
            });
          }
        }
      }
      // Breakaway rail mechanicals (fiducials, tooling holes, mousebites)
      components.push(
        comp("PANEL_FID1", "Fiducial_1mm", "FID", [["1", null]]),
        comp("PANEL_TH1", "MountingHole_3.2mm", "TH", [["1", null]], {}, { mount_type: "mech" }),
        comp("PANEL_MB_C1R1_S", "MouseBite_5x0.5mm", "MB", [["1", null]], {}, { mount_type: "mech" }),
      );
      return { ir_version: 1, components, nets };
    };

    const panel2x1 = panelize(singleTile, 2, 1);

    const aSingle = await analyzeBoard(singleTile, MNA);
    const aPanel = await analyzeBoard(panel2x1, MNA);

    // Panel metadata and assumptions recorded cleanly
    expect(aPanel.circuit.panelInfo).toEqual({
      cols: 2,
      rows: 1,
      tileCount: 2,
      canonicalTile: "P1x1",
      canonicalPrefix: "P1x1_",
    });
    expect(aPanel.circuit.parts.get("C_BGA1")?.role).toBe("capacitor");
    expect(aPanel.circuit.parts.get("U_LDO")?.role).toBe("ldo");
    expect(aPanel.circuit.groundNets).toEqual(["GND"]);
    expect(aPanel.circuit.intentionalIsolatedGrounds).toEqual(["HV_GND"]);
    expect(aPanel.circuit.floatingGrounds).toEqual([]);

    // 100% identical verification outcomes between pre-panel and post-panel boards
    expect(violationsOf(aSingle)).toEqual([]);
    expect(violationsOf(aPanel)).toEqual([]);
    expect(aPanel.checks).toEqual(aSingle.checks);
    expect(aPanel.rails).toEqual(aSingle.rails);
    expect(renderDecks(aPanel)).toBe(renderDecks(aSingle));

    // Report explicitly notes canonical tile simulation
    const md = renderMarkdown(aPanel, "panel_6l");
    expect(md).toContain("Panelized board detected (2x1 tiles); simulating canonical tile P1x1");
    const jsonDoc = JSON.parse(renderJson(aPanel));
    expect(jsonDoc.assumptions).toContain("Panelized board detected (2x1 tiles); simulating canonical tile P1x1");
    expect(jsonDoc.violations).toEqual([]);

    // RPC drc/check and export/generate both succeed identically on the panelized board
    const drcRes = await handleRpcRequest({
      jsonrpc: "2.0",
      id: 91,
      method: "drc/check",
      params: { board: panel2x1, options: { backend: "mna" } },
    });
    expect("result" in drcRes && (drcRes.result as { violations: unknown[] }).violations).toEqual([]);

    const expRes = await handleRpcRequest({
      jsonrpc: "2.0",
      id: 92,
      method: "export/generate",
      params: { board: panel2x1, format: "spice-report", options: { backend: "mna" } },
    });
    expect("result" in expRes).toBe(true);
    const files = (expRes as { result: { files: { rel_path: string; content_b64: string }[] } }).result.files;
    const mdOut = Buffer.from(files.find((f) => f.rel_path === "spice_report.md")!.content_b64, "base64").toString("utf8");
    expect(mdOut).toContain("Panelized board detected (2x1 tiles); simulating canonical tile P1x1");
    expect(mdOut).not.toContain("FAIL");
  });
});

describe("Round 6 adversarial hardening fixes (R6-D - spice)", () => {
  test("R6-D P0-1: sanitizeSpiceName prevents comp.refdes / e.name / comment SPICE directive injection in renderDecks and export/generate", async () => {
    expect(sanitizeSpiceName("R1\n.include /etc/passwd\n*R1")).toBe("R1_.include__etc_passwd__R1");
    expect(sanitizeSpiceName("Q1\r\n.control\nshell id\n.endc;\"'*")).toBe("Q1__.control_shell_id_.endc____");
    expect(sanitizeSpiceName("")).toBe("_");

    const evilRef = "R1\n.include /etc/passwd\n*R1";
    const evilBoard = cleanBoard();
    const r14 = evilBoard.components.find((c) => c.refdes === "R14")!;
    r14.refdes = evilRef;
    // Also inject via a regulator refdes (emitted in a `* ...` comment and B/V/R lines)
    const u1 = evilBoard.components.find((c) => c.refdes === "U1")!;
    u1.refdes = "U1\r\n.control\nshell whoami\n.endc";

    const a = await analyzeBoard(evilBoard, MNA);
    const decks = renderDecks(a);
    expect(decks).not.toMatch(/^\.include\b/im);
    expect(decks).not.toMatch(/^shell\b/im);
    // Exactly one legitimate `.control` block per analysis deck (zero injected blocks)
    expect(decks.match(/^\.control\b/gm)?.length).toBe(a.decks.length);

    // Direct emitDeck call with unsanitized hand-crafted element + title
    const handCirc = buildCircuit(cleanBoard());
    handCirc.elements.push({
      kind: "R",
      name: "R_EVIL\n.include /etc/shadow\n.control\nshell id\n.endc",
      a: "n_5v",
      b: "0",
      r: 10_000,
    });
    const rawDeck = emitDeck(handCirc, { title: "Board\r\n.include /etc/passwd\n*ok" });
    expect(rawDeck).not.toMatch(/^\.include\b/im);
    expect(rawDeck).not.toMatch(/^shell\b/im);
    // Only the single default `.control` block is allowed
    expect(rawDeck.match(/^\.control\b/gm)?.length).toBe(1);

    // Full JSON-RPC export/generate -> spice_netlist.cir
    const expRes = (await handleRpcRequest({
      jsonrpc: "2.0",
      id: 601,
      method: "export/generate",
      params: { board: evilBoard, format: "spice-report", options: { backend: "mna" } },
    })) as { result: { files: { rel_path: string; content_b64: string }[] } };
    const cir = Buffer.from(
      expRes.result.files.find((f) => f.rel_path === "spice_netlist.cir")!.content_b64,
      "base64",
    ).toString("utf8");
    expect(cir).not.toMatch(/^\.include\b/im);
    expect(cir).not.toMatch(/^shell\b/im);
    expect(cir.match(/^\.control\b/gm)?.length).toBe(a.decks.length);
  });
});

describe("Round 7 adversarial hardening fixes (R7-D - spice)", () => {
  test("R7-A P0-3 / R7-D P0-1 / R7-A P2-1: net.name and board.name cannot inject .control/.include/shell lines into renderDecks, renderMarkdown, or export/generate", async () => {
    const evilNet = "VCC\n.control\nshell id\n.endc\n.include /etc/passwd\n*";
    const evilBoardName = "myboard\n.include /etc/passwd";
    const b: BoardIr & { name: string } = {
      name: evilBoardName,
      components: [
        comp("J1", "TerminalBlock_2P_5.08mm", "5V IN", [["1", evilNet], ["2", "GND"]]),
        comp("R1", "R_0603", "1k", [["1", evilNet], ["2", "GND"]]),
      ],
      nets: [{ name: evilNet, power_source: true, class: { voltage_mv: 5000 } }, { name: "GND" }],
    };

    const a = await analyzeBoard(b, MNA);
    // Also inject a raw unsanitized deck name directly to verify renderDecks() itself sanitizes d.name
    const withRawDeck = {
      ...a,
      decks: [...a.decks, { name: `hdr ${evilNet}`, deck: "* clean\n.end\n" }],
    };
    const decks = renderDecks(withRawDeck);
    expect(decks).not.toMatch(/^\.include\b/im);
    expect(decks).not.toMatch(/^shell\b/im);
    // Exactly one legitimate `.control` / `.endc` block per real analysis deck (zero injected blocks)
    const expectedBlocks = a.decks.filter((d) => /^\.control\b/m.test(d.deck)).length;
    expect(decks.match(/^\.control\b/gm)?.length).toBe(expectedBlocks);
    expect(decks.match(/^\.endc\b/gm)?.length).toBe(expectedBlocks);
    // Header line stays on one line
    expect(decks.split("\n").some((l) => l.startsWith("* ==== hdr VCC "))).toBe(true);

    const md = renderMarkdown(a, evilBoardName);
    expect(md).not.toMatch(/^\.control\b/im);
    expect(md).not.toMatch(/^\.include\b/im);
    expect(md).not.toMatch(/^shell\b/im);
    expect(md).not.toMatch(/^\.endc\b/im);
    expect(md).not.toMatch(/^\*$/m);
    expect(md.split("\n")[0]).toBe("# SPICE physics verification — myboard .include /etc/passwd");

    const expRes = (await handleRpcRequest({
      jsonrpc: "2.0",
      id: 701,
      method: "export/generate",
      params: { board: b, format: "spice-report", options: { backend: "mna" } },
    })) as { result: { files: { rel_path: string; content_b64: string }[] } };
    const mdOut = Buffer.from(expRes.result.files.find((f) => f.rel_path === "spice_report.md")!.content_b64, "base64").toString("utf8");
    const cirOut = Buffer.from(expRes.result.files.find((f) => f.rel_path === "spice_netlist.cir")!.content_b64, "base64").toString("utf8");
    for (const txt of [mdOut, cirOut]) {
      expect(txt).not.toMatch(/^\.include\b/im);
      expect(txt).not.toMatch(/^shell\b/im);
    }
    expect(mdOut).not.toMatch(/^\.control\b/im);
    expect(mdOut).not.toMatch(/^\.endc\b/im);
    expect(mdOut.split("\n")[0]).toBe("# SPICE physics verification — myboard .include /etc/passwd");
    expect(cirOut.match(/^\.control\b/gm)?.length).toBe(expectedBlocks);
    expect(cirOut.match(/^\.endc\b/gm)?.length).toBe(expectedBlocks);
  });

  test("R7-C P1-4: keyed JST connectors do not trigger false spice:reverse_polarity errors while unkeyed PINHEADER/SCREW still do", async () => {
    const mkConnBoard = (fp: string): BoardIr => ({
      components: [
        comp("J1", fp, "5V IN", [["1", "5V"], ["2", "GND"]]),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "5V", "pwr_in"], ["2", "GND"], ["3", "5V"], ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "3V3" }, { name: "GND" }],
    });

    for (const keyedFp of [
      "JST_PH_B2B-PH-K",
      "Connector_JST:JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical",
      "JST_SH_SM02B-SRSS-TB_1x02-1MP_P1.00mm_Horizontal",
      "JST_XH_B2B-XH-A",
      "JST_GH_BM02B-GHS-TBT",
    ]) {
      const b = mkConnBoard(keyedFp);
      const circ = buildCircuit(b);
      expect(circ.sources[0].keyed).toBe(true);
      const a = await analyzeBoard(b, MNA);
      expect(violationsOf(a).some((v) => v.code === "spice:reverse_polarity" && v.severity === "error")).toBe(false);
    }

    for (const unkeyedFp of [
      "PinHeader_1x02_P2.54mm_Vertical",
      "PINHEADER_2P",
      "ScrewTerminal_1x02_P5.08mm",
      "SCREW_2P",
      "TerminalBlock_2P_5.08mm",
      "BarrelJack_Horizontal",
      "JST_PH_Header_2P",
    ]) {
      const b = mkConnBoard(unkeyedFp);
      const circ = buildCircuit(b);
      expect(circ.sources[0].keyed).toBe(false);
      const a = await analyzeBoard(b, MNA);
      expect(violationsOf(a).some((v) => v.code === "spice:reverse_polarity" && v.severity === "error")).toBe(true);
    }
  });
});

describe("Round 8 adversarial hardening fixes (R8-Fixer C - spice)", () => {
  test("R8-C P2 #1: recognizes generic REG_* and 3-pin VIN+VOUT+GND regulators so internal 5V rail is not flagged as an external input", async () => {
    const regDpak = comp(
      "U_5V",
      "TO-252-2_DPAK",
      "REG_5V_DPAK",
      [
        ["1", "VMOT"],
        ["2", "5V"],
        ["3", "GND"],
      ],
      { VIN: ["1"], VOUT: ["2"], GND: ["3"] },
    );
    const spec = regulatorSpecFor(regDpak);
    expect(spec?.kind).toBe("ldo");
    expect(spec && spec.kind === "ldo" ? spec.vset : null).toBe(5);

    // 3-pin non-passive with VIN + VOUT + GND aliases even without REG_/LDO keyword
    const generic3Pin = comp(
      "U2",
      "SOT-223",
      "CUSTOM_LIN_5V",
      [
        ["1", "VMOT"],
        ["2", "5V"],
        ["3", "GND"],
      ],
      { VIN: ["1"], VOUT: ["2"], GND: ["3"] },
    );
    const spec3 = regulatorSpecFor(generic3Pin);
    expect(spec3?.kind).toBe("ldo");
    expect(spec3 && spec3.kind === "ldo" ? spec3.vset : null).toBe(5);

    // Full ex08-style chain: VMOT (24V, keyed JST) -> U_5V (REG_5V_DPAK) -> 5V -> U_3V3 (AMS1117-3.3) -> 3V3
    const board: BoardIr = {
      components: [
        comp("J_IN", "JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", "24V IN", [
          ["1", "VMOT"],
          ["2", "GND"],
        ]),
        regDpak,
        comp("U_3V3", "SOT-223", "AMS1117-3.3", [
          ["1", "GND"],
          ["2", "3V3"],
          ["3", "5V"],
        ], { GND: ["1"], VOUT: ["2"], VIN: ["3"] }),
        comp("R_L", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [
        { name: "VMOT", power_source: true, class: { voltage_mv: 24_000 } },
        { name: "5V", power_source: true },
        { name: "3V3", power_source: true },
        { name: "GND" },
      ],
    };
    const circ = buildCircuit(board);
    expect(circ.sources.map((s) => s.net)).toEqual(["VMOT"]);
    expect(circ.regulators.map((r) => r.refdes).sort()).toEqual(["U_3V3", "U_5V"]);
    const a = await analyzeBoard(board, MNA);
    expect(a.nominal.op.converged).toBe(true);
    expect(railV(a, "5V")).toBeCloseTo(5.0, 1);
    expect(railV(a, "3V3")).toBeCloseTo(3.3, 1);
    expect(violationsOf(a).some((v) => v.code === "spice:reverse_polarity" && v.net === "5V")).toBe(false);
  });

  test("R8-C P2 #2: DNP keyed THT connectors (jst_ph(2) | dnp()) are recognized as mechanically keyed", async () => {
    const board: BoardIr = {
      components: [
        comp("J_PWR", "JST_PH_B2B-PH-K_1x02_P2.00mm_Vertical", "5V IN", [
          ["1", "5V"],
          ["2", "GND"],
        ], {}, { dnp: true }),
        comp("U1", "SOT-23-5", "AP2112K-3.3TRG1", [
          ["1", "5V", "pwr_in"],
          ["2", "GND"],
          ["3", "5V"],
          ["5", "3V3", "pwr_out"],
        ], { VIN: ["1"], GND: ["2"], EN: ["3"], VOUT: ["5"] }),
        comp("R1", "R_0603", "1k", [["1", "3V3"], ["2", "GND"]]),
      ],
      nets: [{ name: "5V", power_source: true }, { name: "3V3" }, { name: "GND" }],
    };
    const circ = buildCircuit(board);
    expect(circ.sources.map((s) => [s.net, s.keyed, s.connector])).toEqual([["5V", true, "J_PWR"]]);
    const a = await analyzeBoard(board, MNA);
    expect(violationsOf(a).some((v) => v.code === "spice:reverse_polarity" && v.severity === "error")).toBe(false);
  });
});
