import { describe, expect, test } from "bun:test";
import { chmodSync, mkdtempSync, readFileSync, writeFileSync } from "node:fs";
import { tmpdir } from "node:os";
import { join, resolve } from "node:path";

import { analyzeBoard } from "../src/checks.ts";
import { handleRpcRequest, PLUGIN_INFO, processNdjsonLine } from "../src/index.ts";
import type { BoardIr, ComponentIr } from "../src/ir.ts";
import { buildCircuit, Circuit, diodeModelFor, emitDeck, ldoFixedVoltage, mosfetModelFor, regulatorSpecFor } from "../src/models.ts";
import { renderJson, violationsOf } from "../src/report.ts";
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
  test("unknown values -> one aggregated warning, dependent checks SKIPPED, no false errors", async () => {
    const a = await analyzeBoard(labelledBoard(), MNA);
    expect(a.circuit.unknownValues.map((u) => u.refdes).sort()).toEqual(["R1", "R14", "R2", "R3", "R6", "R8"]);
    const r = (await handleRpcRequest({ jsonrpc: "2.0", id: 3, method: "drc/check", params: { board: labelledBoard(), config: { backend: "mna" } } })) as {
      result: { violations: { severity: string; code: string; message: string }[] };
    };
    expect(r.result.violations.filter((v) => v.severity === "error")).toEqual([]);
    const w = r.result.violations.find((v) => v.code === "spice:value_unknown")!;
    expect(w.message).toContain("R2 'FB TOP'");
    const u1 = a.checks[1].findings.find((f) => f.refdes === "U1")!;
    expect(u1.status).toBe("SKIP");
    expect(u1.message).toContain("FB TOP");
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
