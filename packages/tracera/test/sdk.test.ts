import { describe, expect, test } from "bun:test";
import { spawnSync } from "node:child_process";
import { existsSync, mkdtempSync, readFileSync, rmSync, symlinkSync } from "node:fs";
import { tmpdir } from "node:os";
import { dirname, join, resolve } from "node:path";
import { fileURLToPath } from "node:url";
import {
  evalBoard,
  getSpec,
  lintBoard,
  lintKicadFile,
  renderKicadFile,
  resolveTraceraBinary,
  TraceraSession,
} from "../src/index.ts";

const SIMPLE_BOARD = `
board(25, 20) | corner_radius(1.5) | teardrops()
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG") | dnp() | edge("west", inset=3.0)
R1 = res("0603", "10k") | lcsc("C25804") | near(J1.SIG, gap=1.5, side="east")
C1 = cap("0603", "100nF") | lcsc("C14663") | near(J1["3V3"], gap=1.5, side="east")
net("3V3", [J1["3V3"], C1.1]) | class(current=1.0) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
pour("GND", layer="bottom")
legalize()
autoroute()
`;

describe("tracera precompiled Bun/npm package", () => {
  test("resolves staged precompiled binary", () => {
    const bin = resolveTraceraBinary();
    expect(bin).toContain("tracera");
  });

  test("spec & gbnf retrieval stay within budget", () => {
    const core = getSpec("core");
    expect(core.length).toBeLessThan(2200);
    const gbnf = getSpec("gbnf");
    expect(gbnf).toContain('"true" | "false"');
  });

  test("one-shot evalBoard + lintBoard --json", () => {
    const res = evalBoard(SIMPLE_BOARD, { strict: true, critique: true });
    expect(res.exitCode).toBe(0);
    expect(res.stdout).toContain("ERC=0 DRC=0 UNROUTED=0");

    const rep = lintBoard(SIMPLE_BOARD);
    expect(rep.clean).toBe(true);
    expect(rep.erc_count).toBe(0);
    expect(rep.drc_count).toBe(0);
    expect(rep.unrouted_count).toBe(0);
  });

  test("persistent TraceraSession: Turn-1 -> export -> Turn-2 delta + sync:stale + rollback", async () => {
    const dir = mkdtempSync(join(tmpdir(), "tracera-bun-"));
    try {
      await using session = await TraceraSession.open({ root: dir });
      const t1 = await session.eval(SIMPLE_BOARD, {
        strict: true,
        out: ["board.zip", "board.png"],
        view: "both",
      });
      expect(t1.isError).toBe(false);
      expect(t1.text).toContain("OK |");
      expect(t1.text).toContain("wrote: board.zip, board.png");

      // Turn 2 edit should emit delta AND sync: stale(board.png, board.zip)
      const t2 = await session.eval(`R2 = res("0603", "1k") | beside(R1, gap=1.2, dir="east"); net_add("SIG", [R2.1]); net_add("GND", [R2.2]); legalize(); autoroute()`);
      expect(t2.isError).toBe(false);
      expect(t2.text).toContain("delta:");
      expect(t2.text).toContain("parts+1");
      expect(t2.text).toContain("sync: stale(");

      // Export error must genuinely roll back state (parts stays 4, NOT 5!)
      const bad = await session.eval(`R3 = res("0603", "1k") | at(20, 15)`, {
        out: ["../escape.zip"],
      });
      expect(bad.isError).toBe(true);
      expect(bad.text).toContain("rolled back");

      const parts = await session.inspect({ view: "parts" });
      expect(parts.text).not.toContain("R3");

      // Typed BOM/CPL verify
      const exp = await session.export(["bom.csv", "cpl.csv"], { strict: true });
      expect(exp.isError).toBe(false);
      expect(readFileSync(join(dir, "bom.csv"), "utf8")).toContain("Designator");
      expect(readFileSync(join(dir, "cpl.csv"), "utf8")).toContain("Mid X");
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });

  test("KiCad .kicad_pcb DRC & PNG render oracle via CLI + Bun SDK + MCP", async () => {
    const dir = mkdtempSync(join(tmpdir(), "tracera-kicad-oracle-"));
    try {
      const kpcbPath = join(dir, "board.kicad_pcb");
      const pngPath = join(dir, "oracle.png");
      const r = evalBoard(SIMPLE_BOARD, { strict: true, kicad: kpcbPath });
      expect(r.exitCode).toBe(0);

      const rep = lintKicadFile(kpcbPath);
      expect(rep.clean).toBe(true);
      expect(rep.erc_count).toBe(0);
      expect(rep.drc_count).toBe(0);
      expect(rep.unrouted_count).toBe(0);

      const ren = renderKicadFile(kpcbPath, pngPath, "layers");
      expect(ren.exitCode).toBe(0);
      const pngBytes = readFileSync(pngPath);
      expect(pngBytes[0]).toBe(0x89);
      expect(pngBytes[1]).toBe(0x50);

      await using session = await TraceraSession.open({ root: dir });
      const mcpRes = await session.eval(`import_kicad_file("board.kicad_pcb")`);
      expect(mcpRes.isError).toBe(false);
      expect(mcpRes.text).toContain("ERC=0 DRC=0 UNROUTED=0");
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });

  test("LintReport includes layers/stackup, evalBoard supports gltf/step, and spawn error rejects cleanly", async () => {
    const rep = lintBoard(SIMPLE_BOARD);
    expect(rep.layers).toBe(2);
    expect(typeof rep.stackup).toBe("string");

    const dir = mkdtempSync(join(tmpdir(), "tracera-sdk-ext-"));
    try {
      const gltfPath = join(dir, "board.gltf");
      const stepPath = join(dir, "board.step");
      const r = evalBoard(SIMPLE_BOARD, { strict: true, gltf: gltfPath, step: stepPath });
      expect(r.exitCode).toBe(0);
      expect(existsSync(gltfPath)).toBe(true);
      expect(existsSync(stepPath)).toBe(true);

      // Verify symlinked bin/tracera.mjs runs directly under Node.js (npx / global install case)
      const nodeCheck = spawnSync("node", ["--version"], { encoding: "utf8" });
      if (nodeCheck.status === 0) {
        const here = dirname(fileURLToPath(import.meta.url));
        const realBin = resolve(here, "..", "bin", "tracera.mjs");
        const symBin = join(dir, "tracera-symlink.mjs");
        symlinkSync(realBin, symBin);
        const run = spawnSync("node", [symBin, "spec"], { encoding: "utf8" });
        expect(run.status).toBe(0);
        expect(run.stdout).toContain("Tracera-Pipe Core");
      }
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }

    // Spawn failure on missing binary rejects TraceraSession.open cleanly (no uncaught error)
    const prev = process.env.TRACERA_BINARY;
    process.env.TRACERA_BINARY = "/nonexistent/tracera-missing-binary";
    try {
      let rejected = false;
      try {
        await TraceraSession.open();
      } catch {
        rejected = true;
      }
      expect(rejected).toBe(true);
    } finally {
      if (prev === undefined) delete process.env.TRACERA_BINARY;
      else process.env.TRACERA_BINARY = prev;
    }
  });

  test("v1.4 schematic exports (--schematic, --kicad-sch, --spice, --view schematic) and Phase-1 circuit mode", () => {
    const schSpec = getSpec("schematic");
    expect(schSpec).toContain("Phase-1 Circuit-Only");

    const phase1 = `
J1 = header(1, 3) | pins(1="3V3", 2="GND", 3="SIG")
R1 = res("0603", "10k") | lcsc("C25804")
C1 = cap("0603", "100nF") | lcsc("C14663")
net("3V3", [J1["3V3"], C1.1]) | power_source()
net("SIG", [J1.SIG, R1.1])
net("GND", [J1.GND, C1.2, R1.2])
`;
    const rep = lintBoard(phase1);
    expect(rep.mode).toBe("circuit");
    expect(rep.clean).toBe(true);
    expect(rep.layers).toBe(0);
    expect(rep.stackup).toBe("none");

    const dir = mkdtempSync(join(tmpdir(), "tracera-sdk-sch-"));
    try {
      const schSvg = join(dir, "circuit.sch.svg");
      const schPng = join(dir, "circuit.png");
      const ksch = join(dir, "circuit.kicad_sch");
      const spice = join(dir, "circuit.cir");

      const r = evalBoard(phase1, {
        strict: true,
        schematic: schSvg,
        kicadSch: ksch,
        spice,
        render: schPng,
        view: "schematic",
      });
      expect(r.exitCode).toBe(0);
      expect(r.stdout).toContain("CIRCUIT_OK");
      expect(readFileSync(schSvg, "utf8")).toContain("<svg ");
      expect(readFileSync(schPng)[0]).toBe(0x89);
      expect(readFileSync(ksch, "utf8")).toContain("(kicad_sch");
      expect(readFileSync(spice, "utf8")).toContain("* Tracera SPICE3 Netlist:");

      const kschRep = lintKicadFile(ksch);
      expect(kschRep.mode).toBe("circuit");
      expect(kschRep.clean).toBe(true);
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });

  test("v2.0 plugins spec topic and 8L inner views (in3..in6)", () => {
    const plugSpec = getSpec("plugins");
    expect(plugSpec).toContain("--allow-plugins");
    expect(plugSpec).toContain("use(");
    const dir = mkdtempSync(join(tmpdir(), "tracera-sdk-8l-"));
    try {
      const png = join(dir, "in6.png");
      const src8 = `
board(20, 15, rules="jlcpcb_8l", layers=8)
R1 = res("0603", "10k") | at(6, 7.5)
R2 = res("0603", "10k") | at(14, 7.5)
net("SIG", [R1.1, R2.1])
net("GND", [R1.2, R2.2])
pour("GND", layer="in1")
autoroute()
`;
      const r = evalBoard(src8, { strict: true, render: png, view: "in6" });
      expect(r.exitCode).toBe(0);
      expect(readFileSync(png)[0]).toBe(0x89);
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });

  test("R4 SDK parity: workflow topic, force_export, plugin flags, and -- flag-injection guard", async () => {
    expect(getSpec("workflow")).toContain("Senior-EE");
    expect(() => lintKicadFile("--bogus-flag.kicad_pcb")).toThrow();

    const dir = mkdtempSync(join(tmpdir(), "tracera-sdk-r4-"));
    try {
      const dirty = `board(20, 15)\nR1 = res("0603", "10k") | at(5, 7.5)\nR2 = res("0603", "10k") | at(15, 7.5)\nnet("S", [R1.1, R2.1])\n`;
      const forcedZip = join(dir, "forced.zip");
      const rForced = evalBoard(dirty, { strict: true, forceExport: true, out: forcedZip });
      expect(rForced.exitCode).toBe(2);
      expect(existsSync(forcedZip)).toBe(true);

      await using session = await TraceraSession.open({ root: dir, offline: true });
      const ev = await session.eval(dirty, { strict: true, force_export: true, out: ["s_forced.zip"] });
      expect(ev.isError).toBe(false);
      expect(existsSync(join(dir, "s_forced.zip"))).toBe(true);
      const ex = await session.export(["e_forced.zip"], { strict: true, force_export: true });
      expect(ex.isError).toBe(false);
      expect(existsSync(join(dir, "e_forced.zip"))).toBe(true);
    } finally {
      rmSync(dir, { recursive: true, force: true });
    }
  });
});
