/**
 * Dual simulation backend.
 *
 * 1. **ngspice** (`ngspice -b -n`, deck on stdin, 10 s timeout) when the binary is on PATH (or
 *    `TRACERA_SPICE_NGSPICE` points at it); `.op` results parsed from `print all`, `.tran` from `print v(...)`.
 * 2. **Built-in MNA** (pure TypeScript, always available, deterministic): modified nodal analysis with
 *    Newton-Raphson, SPICE `pnjlim` junction limiting for diodes / Zener / TVS breakdown, step limiting for
 *    MOSFETs, 5 V node-step damping, regulator mode switching (regulate / dropout-or-max-duty / off),
 *    source stepping and gmin stepping fallbacks, and a backward-Euler transient.
 *
 * Both backends consume the same `Circuit` (see models.ts) and all currents / dissipations are derived
 * from node voltages with the same device equations, so checks are backend-independent.
 */

import {
  Circuit,
  DiodeModel,
  Element,
  emitDeck,
  G_ISO_REF,
  GLEAK,
  GMIN,
  MosModel,
  RegElement,
  VT_27C,
} from "./models.ts";

export interface Scenario {
  name: string;
  /** Source name -> voltage override (e.g. reverse polarity). */
  sourceValues?: Map<string, number>;
  /** Sources removed from the circuit for this scenario. */
  disabled?: Set<string>;
}

export interface OpPoint {
  converged: boolean;
  backend: "ngspice" | "mna";
  iterations: number;
  /** Node -> volts (node "0" = 0). */
  v: Map<string, number>;
  notes: string[];
  deck: string;
}

export interface TranResult {
  ok: boolean;
  backend: "ngspice" | "mna";
  t: number[];
  v: Map<string, number[]>;
  notes: string[];
  deck: string;
}

// ---------------------------------------------------------------------------------------------
// Device equations (shared by MNA stamping and post-processing)
// ---------------------------------------------------------------------------------------------

const EXP_LIM = 80;
function limexp(x: number): number {
  return x > EXP_LIM ? Math.exp(EXP_LIM) * (1 + x - EXP_LIM) : Math.exp(x);
}
function dlimexp(x: number): number {
  return x > EXP_LIM ? Math.exp(EXP_LIM) : Math.exp(x);
}

/** Junction current and conductance (no series resistance), including breakdown and GMIN. */
export function junction(m: DiodeModel, vd: number): { i: number; g: number } {
  const nvt = m.n * VT_27C;
  let i = m.is * (limexp(vd / nvt) - 1) + GMIN * vd;
  let g = (m.is / nvt) * dlimexp(vd / nvt) + GMIN;
  if (m.bv !== undefined) {
    const bvt = (m.nbv ?? 1) * VT_27C;
    const arg = -(vd + m.bv) / bvt;
    i -= m.ibv! * limexp(arg);
    g += (m.ibv! / bvt) * dlimexp(arg);
  }
  return { i, g };
}

/** Terminal current of a diode with series resistance (monotone bisection on the junction voltage). */
export function diodeCurrent(m: DiodeModel, vterm: number): number {
  if (!(m.rs > 0)) return junction(m, vterm).i;
  let lo = Math.min(vterm, 0) - 1;
  let hi = Math.max(vterm, 0) + 1;
  for (let k = 0; k < 200 && hi - lo > 1e-12; k++) {
    const mid = 0.5 * (lo + hi);
    const h = junction(m, mid).i - (vterm - mid) / m.rs;
    if (h > 0) hi = mid;
    else lo = mid;
  }
  return (vterm - 0.5 * (lo + hi)) / m.rs;
}

/** Level-1 drain current (A, into the drain terminal) for terminal voltages. */
export function mosId(m: MosModel, vd: number, vg: number, vs: number): number {
  const p = m.type === "N" ? 1 : -1;
  let vds = p * (vd - vs);
  let vgs = p * (vg - vs);
  let sign = 1;
  if (vds < 0) {
    vgs = p * (vg - vd);
    vds = -vds;
    sign = -1;
  }
  const vov = vgs - m.vth;
  let id = 0;
  if (vov > 0) id = vds < vov ? m.kp * (vov * vds - 0.5 * vds * vds) : 0.5 * m.kp * vov * vov;
  return p * sign * id;
}

export function loadCurrent(iload: number, vknee: number, v: number): number {
  return v < vknee ? (iload / vknee) * v : iload;
}

export function regInputCurrent(e: RegElement, vin: number, vint: number, iout: number): number {
  const iq = e.iq * Math.min(Math.max(vin / 0.5, 0), 1);
  if (e.type === "buck") return (Math.max(vint, 0) * Math.max(iout, 0)) / (e.eff * Math.max(vin, 0.5)) + iq;
  return Math.max(iout, 0) + iq;
}

// SPICE3 pnjlim
function pnjlim(vnew: number, vold: number, vt: number, vcrit: number): { v: number; lim: boolean } {
  if (vnew > vcrit && Math.abs(vnew - vold) > 2 * vt) {
    if (vold > 0) {
      const arg = 1 + (vnew - vold) / vt;
      return { v: arg > 0 ? vold + vt * Math.log(arg) : vcrit, lim: true };
    }
    return { v: vt * Math.log(vnew / vt), lim: true };
  }
  return { v: vnew, lim: false };
}

function limitDiode(m: DiodeModel, vnew: number, vold: number): { v: number; lim: boolean } {
  const nvt = m.n * VT_27C;
  const vcrit = nvt * Math.log(nvt / (Math.SQRT2 * m.is));
  let r = pnjlim(vnew, vold, nvt, vcrit);
  if (m.bv !== undefined && r.v < Math.min(0, -m.bv + 10 * nvt)) {
    const bvt = (m.nbv ?? 1) * VT_27C;
    const bcrit = bvt * Math.log(bvt / (Math.SQRT2 * m.ibv!));
    const u = pnjlim(-(r.v + m.bv), -(vold + m.bv), bvt, bcrit);
    r = { v: -(u.v + m.bv), lim: r.lim || u.lim };
  }
  return r;
}

// ---------------------------------------------------------------------------------------------
// Dense LU with partial pivoting
// ---------------------------------------------------------------------------------------------

function luSolve(A: Float64Array, b: Float64Array, n: number): boolean {
  for (let k = 0; k < n; k++) {
    let piv = k;
    let max = Math.abs(A[k * n + k]);
    for (let i = k + 1; i < n; i++) {
      const v = Math.abs(A[i * n + k]);
      if (v > max) (max = v), (piv = i);
    }
    if (max < 1e-300) return false;
    if (piv !== k) {
      for (let j = 0; j < n; j++) {
        const t = A[k * n + j];
        A[k * n + j] = A[piv * n + j];
        A[piv * n + j] = t;
      }
      const t = b[k];
      b[k] = b[piv];
      b[piv] = t;
    }
    const akk = A[k * n + k];
    for (let i = k + 1; i < n; i++) {
      const f = A[i * n + k] / akk;
      if (f === 0) continue;
      A[i * n + k] = 0;
      for (let j = k + 1; j < n; j++) A[i * n + j] -= f * A[k * n + j];
      b[i] -= f * b[k];
    }
  }
  for (let i = n - 1; i >= 0; i--) {
    let s = b[i];
    for (let j = i + 1; j < n; j++) s -= A[i * n + j] * b[j];
    b[i] = s / A[i * n + i];
  }
  return b.every(Number.isFinite);
}

// ---------------------------------------------------------------------------------------------
// MNA system
// ---------------------------------------------------------------------------------------------

type RegMode = "reg" | "clamp" | "off";

interface Ctx {
  scale: number;
  gshunt: number;
  time: number;
  tran: { h: number; xprev: Float64Array } | null;
}

class MnaSystem {
  readonly nodeIdx = new Map<string, number>();
  readonly isoNodeIdx = new Set<number>();
  readonly branchIdx = new Map<string, number>();
  readonly diodeInt = new Map<string, number>();
  readonly elements: Element[];
  readonly nNodes: number;
  readonly n: number;
  readonly srcValue = new Map<string, number>();

  constructor(circ: Circuit, scen: Scenario) {
    this.elements = circ.elements.filter((e) => !(e.kind === "V" && scen.disabled?.has(e.name)));
    let k = 0;
    for (const node of circ.nodes) this.nodeIdx.set(node, k++);
    for (const g of circ.intentionalIsolatedGrounds ?? []) {
      const node = circ.netToNode.get(g);
      const i = node ? this.nodeIdx.get(node) : undefined;
      if (i !== undefined) this.isoNodeIdx.add(i);
    }
    for (const e of this.elements) {
      if (e.kind === "D" && e.model.rs > 0) this.diodeInt.set(e.name, k++);
    }
    this.nNodes = k;
    for (const e of this.elements) {
      if (e.kind === "V" || e.kind === "L" || e.kind === "REG") this.branchIdx.set(e.name, k++);
      if (e.kind === "V") this.srcValue.set(e.name, scen.sourceValues?.get(e.name) ?? e.v);
    }
    this.n = k;
  }

  idx(node: string): number {
    if (node === "0") return -1;
    const i = this.nodeIdx.get(node);
    if (i === undefined) throw new Error(`unknown node ${node}`);
    return i;
  }
}

interface NewtonState {
  vd: Map<string, number>;
  mos: Map<string, { vgs: number; vds: number }>;
}

function val(x: Float64Array, i: number): number {
  return i < 0 ? 0 : x[i];
}

function assemble(
  sys: MnaSystem,
  x: Float64Array,
  modes: Map<string, RegMode>,
  st: NewtonState,
  ctx: Ctx,
  A: Float64Array,
  b: Float64Array,
): boolean {
  const n = sys.n;
  A.fill(0);
  b.fill(0);
  let limited = false;
  const add = (i: number, j: number, v: number) => {
    if (i >= 0 && j >= 0) A[i * n + j] += v;
  };
  const rhs = (i: number, v: number) => {
    if (i >= 0) b[i] += v;
  };
  const cond = (a: number, c: number, g: number) => {
    add(a, a, g);
    add(c, c, g);
    add(a, c, -g);
    add(c, a, -g);
  };
  for (let i = 0; i < sys.nNodes; i++) A[i * n + i] += (sys.isoNodeIdx.has(i) ? G_ISO_REF : GLEAK) + ctx.gshunt;

  for (const e of sys.elements) {
    switch (e.kind) {
      case "R":
        cond(sys.idx(e.a), sys.idx(e.b), 1 / Math.max(e.r, 1e-6));
        break;
      case "C": {
        if (!ctx.tran) break;
        const a = sys.idx(e.a);
        const c = sys.idx(e.b);
        const g = e.c / ctx.tran.h;
        const vp = val(ctx.tran.xprev, a) - val(ctx.tran.xprev, c);
        cond(a, c, g);
        rhs(a, g * vp);
        rhs(c, -g * vp);
        break;
      }
      case "L": {
        const a = sys.idx(e.a);
        const c = sys.idx(e.b);
        const k = sys.branchIdx.get(e.name)!;
        const leq = ctx.tran ? e.l / ctx.tran.h : 0;
        add(a, k, 1);
        add(c, k, -1);
        add(k, a, 1);
        add(k, c, -1);
        add(k, k, -(e.rdc + leq));
        if (ctx.tran) rhs(k, -leq * ctx.tran.xprev[k]);
        break;
      }
      case "V": {
        const p = sys.idx(e.p);
        const m = sys.idx(e.n);
        const k = sys.branchIdx.get(e.name)!;
        let v = sys.srcValue.get(e.name)! * ctx.scale;
        if (ctx.tran && e.ramp) v *= Math.min(ctx.time / e.ramp, 1);
        add(p, k, 1);
        add(m, k, -1);
        add(k, p, 1);
        add(k, m, -1);
        rhs(k, v);
        break;
      }
      case "I": {
        rhs(sys.idx(e.p), -e.i * ctx.scale);
        rhs(sys.idx(e.n), e.i * ctx.scale);
        break;
      }
      case "LOAD": {
        const p = sys.idx(e.p);
        const m = sys.idx(e.n);
        const v0 = val(x, p) - val(x, m);
        const g = v0 < e.vknee ? e.iload / e.vknee : 0;
        const i0 = loadCurrent(e.iload, e.vknee, v0);
        cond(p, m, g);
        rhs(p, -(i0 - g * v0));
        rhs(m, i0 - g * v0);
        break;
      }
      case "D": {
        const a = sys.idx(e.a);
        const k = sys.idx(e.k);
        const j = sys.diodeInt.get(e.name) ?? a;
        if (j !== a) cond(a, j, 1 / e.model.rs);
        const raw = val(x, j) - val(x, k);
        const old = st.vd.get(e.name) ?? 0;
        const lim = limitDiode(e.model, raw, old);
        if (lim.lim) limited = true;
        st.vd.set(e.name, lim.v);
        const { i, g } = junction(e.model, lim.v);
        const ieq = i - g * lim.v;
        cond(j, k, g);
        rhs(j, -ieq);
        rhs(k, ieq);
        break;
      }
      case "M": {
        const d = sys.idx(e.d);
        const g = sys.idx(e.g);
        const s = sys.idx(e.s);
        const vs = val(x, s);
        let vgs = val(x, g) - vs;
        let vds = val(x, d) - vs;
        const old = st.mos.get(e.name);
        if (old) {
          if (Math.abs(vgs - old.vgs) > 2) (vgs = old.vgs + Math.sign(vgs - old.vgs) * 2), (limited = true);
          if (Math.abs(vds - old.vds) > 4) (vds = old.vds + Math.sign(vds - old.vds) * 4), (limited = true);
        }
        st.mos.set(e.name, { vgs, vds });
        const v0 = [vs + vds, vs + vgs, vs];
        const f = (v: number[]) => mosId(e.model, v[0], v[1], v[2]);
        const i0 = f(v0);
        const dv = 1e-7;
        const der = [0, 1, 2].map((t) => {
          const vp = v0.slice();
          vp[t] += dv;
          return (f(vp) - i0) / dv;
        });
        const cols = [d, g, s];
        let lin = i0;
        for (let t = 0; t < 3; t++) {
          add(d, cols[t], der[t]);
          add(s, cols[t], -der[t]);
          lin -= der[t] * v0[t];
        }
        rhs(d, -lin);
        rhs(s, lin);
        cond(d, s, 1e-9);
        break;
      }
      case "REG": {
        const vin = sys.idx(e.vin);
        const gnd = sys.idx(e.gnd);
        const int = sys.idx(e.int);
        const out = sys.idx(e.out);
        const fb = e.fb ? sys.idx(e.fb) : -1;
        const k = sys.branchIdx.get(e.name)!;
        const mode = modes.get(e.name) ?? "reg";
        cond(int, out, 1 / e.rout);
        add(int, k, -1);
        add(gnd, k, 1);
        if (mode === "off") {
          add(k, k, 1);
        } else if (mode === "clamp") {
          add(k, int, 1);
          add(k, gnd, -1);
          if (e.type === "buck") {
            add(k, vin, -e.dmax);
            add(k, gnd, e.dmax);
          } else {
            add(k, vin, -1);
            add(k, gnd, 1);
            rhs(k, -e.vdrop);
          }
        } else if (e.vset !== null) {
          add(k, int, 1);
          add(k, gnd, -1);
          rhs(k, e.vset);
        } else if (e.type === "buck") {
          add(k, fb, 1);
          add(k, gnd, -1);
          rhs(k, e.vref);
        } else {
          add(k, int, 1);
          add(k, fb, -1);
          rhs(k, e.vref);
        }
        // Input current (numerical Jacobian over vin, gnd, int, iout)
        const cols = [vin, gnd, int, k];
        const v0 = cols.map((c) => val(x, c));
        const f = (v: number[]) => regInputCurrent(e, v[0] - v[1], v[2] - v[1], v[3]);
        const i0 = f(v0);
        let lin = i0;
        for (let t = 0; t < 4; t++) {
          const vp = v0.slice();
          const dv = t === 3 ? 1e-9 + 1e-7 * Math.abs(v0[3]) : 1e-7;
          vp[t] += dv;
          const dd = (f(vp) - i0) / dv;
          if (dd === 0 || cols[t] < 0) {
            lin -= dd * v0[t];
            continue;
          }
          add(vin, cols[t], dd);
          add(gnd, cols[t], -dd);
          lin -= dd * v0[t];
        }
        rhs(vin, -lin);
        rhs(gnd, lin);
        break;
      }
    }
  }
  return limited;
}

function newton(
  sys: MnaSystem,
  x0: Float64Array,
  modes: Map<string, RegMode>,
  ctx: Ctx,
  maxIter = 200,
): { x: Float64Array; ok: boolean; iters: number } {
  const n = sys.n;
  const A = new Float64Array(n * n);
  const b = new Float64Array(n);
  let x = Float64Array.from(x0);
  const st: NewtonState = { vd: new Map(), mos: new Map() };
  // seed limiting memory from the initial guess
  for (const e of sys.elements) {
    if (e.kind === "D") {
      const j = sys.diodeInt.get(e.name) ?? sys.idx(e.a);
      st.vd.set(e.name, val(x, j) - val(x, sys.idx(e.k)));
    } else if (e.kind === "M") {
      const s = val(x, sys.idx(e.s));
      st.mos.set(e.name, { vgs: val(x, sys.idx(e.g)) - s, vds: val(x, sys.idx(e.d)) - s });
    }
  }
  for (let it = 1; it <= maxIter; it++) {
    const limited = assemble(sys, x, modes, st, ctx, A, b);
    if (!luSolve(A, b, n)) return { x, ok: false, iters: it };
    let conv = !limited;
    const xn = new Float64Array(n);
    for (let i = 0; i < n; i++) {
      let d = b[i] - x[i];
      if (i < sys.nNodes) {
        if (Math.abs(d) > 5) (d = Math.sign(d) * 5), (conv = false);
        if (Math.abs(d) > 1e-6 + 1e-6 * Math.abs(x[i])) conv = false;
      } else if (Math.abs(d) > 1e-9 + 1e-6 * Math.abs(x[i])) conv = false;
      xn[i] = x[i] + d;
    }
    x = xn;
    if (conv && it > 1) return { x, ok: true, iters: it };
  }
  return { x, ok: false, iters: maxIter };
}

function regDecide(sys: MnaSystem, e: RegElement, x: Float64Array, mode: RegMode): RegMode {
  const v = (node: string) => val(x, sys.idx(node));
  const vin = v(e.vin) - v(e.gnd);
  const vint = v(e.int) - v(e.gnd);
  const ib = x[sys.branchIdx.get(e.name)!];
  const eps = 1e-6;
  const ceiling = e.type === "buck" ? e.dmax * vin : vin - e.vdrop;
  const dead = e.type === "buck" ? vin < e.uvlo : ceiling <= 0;
  if (dead) return "off";
  // Would the regulation loop ask for a lower output than the ceiling?
  const regWantsLower = (): boolean => {
    if (e.vset !== null) return e.vset < ceiling;
    if (e.type === "buck") return v(e.fb!) - v(e.gnd) > e.vref + eps;
    return v(e.int) - v(e.fb!) > e.vref + eps;
  };
  const belowSetpoint = (): boolean => {
    if (e.vset !== null) return v(e.out) - v(e.gnd) < e.vset - eps;
    if (e.type === "buck") return v(e.fb!) - v(e.gnd) < e.vref - eps;
    return v(e.out) - v(e.fb!) < e.vref - eps;
  };
  if (mode === "reg") {
    if (vint > ceiling + eps) return "clamp";
    if (ib < -1e-6 || vint < -eps) return "off";
    return "reg";
  }
  if (mode === "clamp") {
    if (ib < -1e-6) return "off";
    return regWantsLower() ? "reg" : "clamp";
  }
  return belowSetpoint() ? "reg" : "off";
}

function solveWithModes(
  sys: MnaSystem,
  x0: Float64Array,
  modes: Map<string, RegMode>,
  ctxBase: Omit<Ctx, "scale" | "gshunt">,
  notes: string[],
): { x: Float64Array; ok: boolean; iters: number } {
  const regs = sys.elements.filter((e): e is RegElement => e.kind === "REG");
  const seen = new Set<string>();
  let total = 0;
  let last = { x: x0, ok: false, iters: 0 };
  for (let pass = 0; pass < 40; pass++) {
    let r = newton(sys, last.ok ? last.x : x0, modes, { ...ctxBase, scale: 1, gshunt: 0 });
    total += r.iters;
    if (!r.ok && !ctxBase.tran) {
      // source stepping
      let x = new Float64Array(sys.n);
      let ok = true;
      for (const scale of [0.02, 0.05, 0.1, 0.2, 0.35, 0.5, 0.65, 0.8, 0.9, 0.97, 1]) {
        const s = newton(sys, x, modes, { ...ctxBase, scale, gshunt: 0 });
        total += s.iters;
        if (!s.ok) {
          ok = false;
          break;
        }
        x = s.x;
      }
      if (ok) {
        r = { x, ok: true, iters: total };
        if (!notes.includes("source stepping")) notes.push("source stepping");
      } else {
        // gmin stepping
        x = new Float64Array(sys.n);
        ok = true;
        for (const gshunt of [1e-2, 1e-3, 1e-4, 1e-5, 1e-6, 1e-7, 1e-8, 0]) {
          const s = newton(sys, x, modes, { ...ctxBase, scale: 1, gshunt });
          total += s.iters;
          if (!s.ok) {
            ok = false;
            break;
          }
          x = s.x;
        }
        if (ok) {
          r = { x, ok: true, iters: total };
          if (!notes.includes("gmin stepping")) notes.push("gmin stepping");
        }
      }
    }
    last = { ...r, iters: total };
    if (!r.ok) return last;
    const key = regs.map((e) => modes.get(e.name)).join(",");
    seen.add(key);
    let changed = false;
    for (const e of regs) {
      const m = regDecide(sys, e, r.x, modes.get(e.name) ?? "reg");
      if (m !== modes.get(e.name)) (modes.set(e.name, m), (changed = true));
    }
    if (!changed) return last;
    const nk = regs.map((e) => modes.get(e.name)).join(",");
    if (seen.has(nk)) {
      notes.push("regulator mode oscillation; operating point did not settle");
      return { ...last, ok: false };
    }
  }
  notes.push("regulator mode loop did not settle within 40 iterations");
  return { ...last, ok: false };
}

/** DC operating point with the built-in MNA solver. */
export function mnaOp(circ: Circuit, scen: Scenario): OpPoint & { regModes: Map<string, string> } {
  const sys = new MnaSystem(circ, scen);
  const modes = new Map<string, RegMode>();
  for (const e of sys.elements) if (e.kind === "REG") modes.set(e.name, "reg");
  const notes: string[] = [];
  const r = solveWithModes(sys, new Float64Array(sys.n), modes, { time: 0, tran: null }, notes);
  const v = new Map<string, number>([["0", 0]]);
  for (const [node, i] of sys.nodeIdx) v.set(node, r.x[i]);
  return {
    converged: r.ok,
    backend: "mna",
    iterations: r.iters,
    v,
    notes,
    deck: "",
    regModes: new Map([...modes.entries()]),
  };
}

/** Backward-Euler transient from an all-zero initial state (power-up, "uic"). */
export function mnaTran(circ: Circuit, tstop: number, probesIn: string[], points = 400): TranResult {
  const probes = [...new Set(probesIn)];
  const sys = new MnaSystem(circ, { name: "tran" });
  const modes = new Map<string, RegMode>();
  for (const e of sys.elements) if (e.kind === "REG") modes.set(e.name, "reg");
  const notes: string[] = [];
  const times: number[] = [0];
  const t0 = tstop * 1e-6;
  for (let k = 0; k < points; k++) times.push(t0 * Math.pow(tstop / t0, k / (points - 1)));
  let x = new Float64Array(sys.n);
  const out = new Map<string, number[]>(probes.map((p) => [p, [0]]));
  const tOut: number[] = [0];
  let ok = true;
  for (let k = 1; k < times.length; k++) {
    const h = times[k] - times[k - 1];
    const r = solveWithModes(sys, x, modes, { time: times[k], tran: { h, xprev: x } }, notes);
    if (!r.ok) {
      ok = false;
      notes.push(`transient Newton failure at t=${times[k].toExponential(3)} s`);
      break;
    }
    x = r.x;
    tOut.push(times[k]);
    for (const p of probes) out.get(p)!.push(p === "0" ? 0 : x[sys.idx(p)]);
  }
  return { ok, backend: "mna", t: tOut, v: out, notes, deck: "" };
}

// ---------------------------------------------------------------------------------------------
// ngspice backend
// ---------------------------------------------------------------------------------------------

export interface NgspiceRun {
  ok: boolean;
  stdout: string;
  stderr: string;
  error?: string;
}

export function findNgspice(env: Record<string, string | undefined> = process.env): string | null {
  const explicit = env.TRACERA_SPICE_NGSPICE;
  if (explicit) return explicit;
  try {
    return Bun.which("ngspice");
  } catch {
    return null;
  }
}

export async function runNgspice(bin: string, deck: string, timeoutMs = 10_000): Promise<NgspiceRun> {
  let proc: ReturnType<typeof Bun.spawn>;
  try {
    proc = Bun.spawn([bin, "-b", "-n"], {
      stdin: new TextEncoder().encode(deck),
      stdout: "pipe",
      stderr: "pipe",
      env: { PATH: process.env.PATH ?? "/usr/bin:/bin", LC_ALL: "C", HOME: process.env.TMPDIR ?? "/tmp" },
    });
  } catch (e) {
    return { ok: false, stdout: "", stderr: "", error: `spawn failed: ${(e as Error).message}` };
  }
  let timer: ReturnType<typeof setTimeout> | undefined;
  const timeout = new Promise<"timeout">((res) => {
    timer = setTimeout(() => res("timeout"), timeoutMs);
  });
  const done = Promise.all([
    new Response(proc.stdout as ReadableStream).text(),
    new Response(proc.stderr as ReadableStream).text(),
    proc.exited,
  ]);
  const first = await Promise.race([done, timeout]);
  clearTimeout(timer);
  if (first === "timeout") {
    // Do not wait for the pipes: a killed wrapper's children may still hold them open.
    proc.kill(9);
    return { ok: false, stdout: "", stderr: "", error: `ngspice timed out after ${timeoutMs} ms` };
  }
  const [stdout, stderr, code] = first;
  if (code !== 0) return { ok: false, stdout, stderr, error: `ngspice exited with code ${code}` };
  const fatal = /(^|\n)\s*(Error|error):|singular matrix|no convergence|Timestep too small|simulation\(s\) aborted/i.exec(`${stdout}\n${stderr}`);
  if (fatal) return { ok: false, stdout, stderr, error: `ngspice reported: ${fatal[0].trim()}` };
  return { ok: true, stdout, stderr };
}

/** Parse `print all` output of an `.op` (`name = value`, `v(name) = value`, `vsrc#branch = value`). */
export function parseNgspiceOp(stdout: string): Map<string, number> {
  const out = new Map<string, number>();
  for (const line of stdout.split(/\r?\n/)) {
    const m = /^\s*([A-Za-z0-9_#().:,+-]+)\s*=\s*([-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?)\s*$/.exec(line);
    if (!m) continue;
    let key = m[1].toLowerCase();
    const vm = /^v\(([^,()]+)\)$/.exec(key);
    if (vm) key = vm[1];
    out.set(key, Number(m[2]));
  }
  return out;
}

/** Parse `print v(a) v(b)` transient tables (`Index time v(a) v(b)` rows; repeated page headers ignored). */
export function parseNgspiceTran(stdout: string, probes: string[]): { t: number[]; v: Map<string, number[]> } {
  const t: number[] = [];
  const v = new Map<string, number[]>(probes.map((p) => [p, []]));
  const numRe = /^[-+]?(?:\d+\.?\d*|\.\d+)(?:[eE][-+]?\d+)?$/;
  let lastIdx = -1;
  for (const line of stdout.split(/\r?\n/)) {
    const cols = line.trim().split(/\s+/);
    if (cols.length !== probes.length + 2 || !/^\d+$/.test(cols[0]) || !cols.slice(1).every((c) => numRe.test(c))) continue;
    const idx = Number(cols[0]);
    if (idx <= lastIdx) continue;
    lastIdx = idx;
    t.push(Number(cols[1]));
    probes.forEach((p, i) => v.get(p)!.push(Number(cols[i + 2])));
  }
  return { t, v };
}

// ---------------------------------------------------------------------------------------------
// Backend facade
// ---------------------------------------------------------------------------------------------

export interface Backend {
  kind: "ngspice" | "mna";
  bin: string | null;
  reason: string;
}

export function chooseBackend(pref: string | undefined, env: Record<string, string | undefined> = process.env): Backend {
  const want = (pref ?? env.TRACERA_SPICE_BACKEND ?? "auto").toLowerCase();
  if (want === "mna" || want === "builtin") return { kind: "mna", bin: null, reason: "built-in MNA solver (requested)" };
  const bin = findNgspice(env);
  if (bin) return { kind: "ngspice", bin, reason: `ngspice batch mode (${bin})` };
  return {
    kind: "mna",
    bin: null,
    reason: want === "ngspice" ? "ngspice requested but not found on PATH; built-in MNA solver used" : "ngspice not found on PATH; built-in MNA solver used",
  };
}

export async function operatingPoint(circ: Circuit, scen: Scenario, backend: Backend): Promise<OpPoint> {
  const deck = emitDeck(circ, { title: `Tracera SPICE .op — ${scen.name}`, sourceValues: scen.sourceValues, disabled: scen.disabled });
  if (backend.kind === "ngspice" && backend.bin) {
    const run = await runNgspice(backend.bin, deck);
    if (run.ok) {
      const parsed = parseNgspiceOp(run.stdout);
      const v = new Map<string, number>([["0", 0]]);
      const missing: string[] = [];
      for (const node of circ.nodes) {
        const x = parsed.get(node);
        if (x === undefined) missing.push(node);
        else v.set(node, x);
      }
      if (missing.length === 0) return { converged: true, backend: "ngspice", iterations: 0, v, notes: [], deck };
      const mna = mnaOp(circ, scen);
      return { ...mna, deck, notes: [...mna.notes, `ngspice output missing ${missing.length} node(s) (${missing.slice(0, 3).join(", ")}); fell back to built-in MNA`] };
    }
    const mna = mnaOp(circ, scen);
    return { ...mna, deck, notes: [...mna.notes, `${run.error}; fell back to built-in MNA`] };
  }
  const r = mnaOp(circ, scen);
  return { ...r, deck };
}

export async function transient(circ: Circuit, tstop: number, probesIn: string[], backend: Backend): Promise<TranResult> {
  const probes = [...new Set(probesIn.filter((p) => p !== "0"))];
  const tstep = tstop / 400;
  const analysis = `.control\nset width=256\ntran ${tstep.toPrecision(4)} ${tstop.toPrecision(4)} uic\nprint ${probes.map((p) => `v(${p})`).join(" ")}\n.endc`;
  const deck = emitDeck(circ, { title: "Tracera SPICE .tran", analysis });
  if (backend.kind === "ngspice" && backend.bin) {
    const run = await runNgspice(backend.bin, deck);
    if (run.ok) {
      const parsed = parseNgspiceTran(run.stdout, probes);
      if (parsed.t.length >= 10) return { ok: true, backend: "ngspice", t: parsed.t, v: parsed.v, notes: [], deck };
      const r = mnaTran(circ, tstop, probes);
      return { ...r, deck, notes: [...r.notes, "ngspice .tran output not parseable; fell back to built-in MNA"] };
    }
    const r = mnaTran(circ, tstop, probes);
    return { ...r, deck, notes: [...r.notes, `${run.error}; fell back to built-in MNA`] };
  }
  const r = mnaTran(circ, tstop, probes);
  return { ...r, deck };
}

// ---------------------------------------------------------------------------------------------
// Post-processing: element currents / power from node voltages (backend independent)
// ---------------------------------------------------------------------------------------------

export interface ElementOp {
  name: string;
  ref?: string;
  kind: Element["kind"];
  /** Main current (A): R a->b, D anode->cathode, M into drain, V delivered, LOAD p->n, REG output. */
  i: number;
  /** Dissipated power (W) (for V: delivered power). */
  p: number;
  /** Terminal voltage (V) of the main branch (R/D/LOAD) or Vgs/Vds for MOSFETs. */
  v: number;
  vgs?: number;
  vds?: number;
  iin?: number;
}

export function elementOps(circ: Circuit, op: OpPoint, scen: Scenario): Map<string, ElementOp> {
  const V = (n: string) => op.v.get(n) ?? 0;
  const out = new Map<string, ElementOp>();
  // KCL-derived source currents: sum of element currents leaving the source's + node
  const nodeOut = new Map<string, number>();
  const leave = (node: string, i: number) => nodeOut.set(node, (nodeOut.get(node) ?? 0) + i);
  for (const e of circ.elements) {
    switch (e.kind) {
      case "R": {
        const v = V(e.a) - V(e.b);
        const i = v / e.r;
        out.set(e.name, { name: e.name, ref: e.ref, kind: "R", i, p: v * i, v });
        leave(e.a, i);
        leave(e.b, -i);
        break;
      }
      case "L": {
        const v = V(e.a) - V(e.b);
        const i = v / e.rdc;
        out.set(e.name, { name: e.name, ref: e.ref, kind: "L", i, p: v * i, v });
        leave(e.a, i);
        leave(e.b, -i);
        break;
      }
      case "D": {
        const v = V(e.a) - V(e.k);
        const i = diodeCurrent(e.model, v);
        out.set(e.name, { name: e.name, ref: e.ref, kind: "D", i, p: v * i, v });
        leave(e.a, i);
        leave(e.k, -i);
        break;
      }
      case "M": {
        const id = mosId(e.model, V(e.d), V(e.g), V(e.s));
        const vds = V(e.d) - V(e.s);
        out.set(e.name, { name: e.name, ref: e.ref, kind: "M", i: id, p: Math.abs(id * vds), v: vds, vgs: V(e.g) - V(e.s), vds });
        leave(e.d, id);
        leave(e.s, -id);
        break;
      }
      case "LOAD": {
        const v = V(e.p) - V(e.n);
        const i = loadCurrent(e.iload, e.vknee, v);
        out.set(e.name, { name: e.name, ref: e.ref, kind: "LOAD", i, p: v * i, v });
        leave(e.p, i);
        leave(e.n, -i);
        break;
      }
      case "REG": {
        const iout = (V(e.int) - V(e.out)) / e.rout;
        const vin = V(e.vin) - V(e.gnd);
        const iin = regInputCurrent(e, vin, V(e.int) - V(e.gnd), iout);
        const p = vin * iin - (V(e.out) - V(e.gnd)) * iout;
        out.set(e.name, { name: e.name, ref: e.ref, kind: "REG", i: iout, p, v: V(e.out) - V(e.gnd), iin });
        leave(e.vin, iin);
        leave(e.gnd, -iin);
        leave(e.out, -iout);
        leave(e.gnd, iout);
        break;
      }
      default:
        break;
    }
  }
  for (const e of circ.elements) {
    if (e.kind !== "V" || scen.disabled?.has(e.name)) continue;
    const i = (nodeOut.get(e.p) ?? 0) + GLEAK * V(e.p);
    const v = scen.sourceValues?.get(e.name) ?? e.v;
    out.set(e.name, { name: e.name, ref: e.ref, kind: "V", i, p: v * i, v });
  }
  return out;
}
