/**
 * Provably watertight closed 2-manifold triangle mesh builder for glTF 2.0.
 *
 * Every geometric helper (`addBox`, `addLoftedRings`, `addSweptTube`,
 * `addHollowExtrusion`, `addPolygonPrism`) emits strictly closed 2-manifold solids
 * with outward right-hand-rule winding, exact flat unit normals, and clean f32 coordinates.
 */

import {
  joinHolesIntoOuter,
  localToBoardFloatNm,
  normalizeCcw,
  polygonArea2x,
  Pt2,
  stripCollinearCcw,
  triangulateCcw,
  triangulateFastCcw,
} from "./ir.ts";

export type Vec3 = [number, number, number];

export function cleanF32(v: number): number {
  const f = Math.fround(v);
  if (!Number.isFinite(f) || f === 0) return 0;
  return f;
}

export function nmToM(nm: number): number {
  return cleanF32(nm * 1e-9);
}

/**
 * Component-local (nm) -> World (m, f32) transform.
 *
 * Top side:    (lx, ly, lz) -> rotate(lx, ly, θ) + compPos, z = zSurface + lz   (det = +1)
 * Bottom side: (lx, ly, lz) -> rotate(-lx, ly, θ) + compPos, z = zSurface - lz  (det = +1)
 *
 * Notice Bottom is a rigid 180° rotation about the local Y axis (mirroring X and flipping Z),
 * preserving right-hand orientation (`det = +1`) so every lead lands directly on `pad.world_pos`.
 * If `flipWinding` is explicitly set (e.g. a mirror transform with `det < 0`), triangle winding
 * is automatically reversed so outward normals always hold.
 */
export interface LocalTransform {
  compPos: Pt2;
  compRotMdeg: number;
  isBottom: boolean;
  zSurfaceNm: number;
  flipWinding?: boolean;
}

export function transformLocalNmToWorldM(
  lx: number,
  ly: number,
  lz: number,
  xform?: LocalTransform,
): Vec3 {
  if (!xform) {
    return [nmToM(lx), nmToM(ly), nmToM(lz)];
  }
  const [wxNm, wyNm] = localToBoardFloatNm(
    lx,
    ly,
    xform.compPos,
    xform.compRotMdeg,
    xform.isBottom,
  );
  const wzNm = xform.isBottom ? xform.zSurfaceNm - lz : xform.zSurfaceNm + lz;
  return [nmToM(wxNm), nmToM(wyNm), nmToM(wzNm)];
}

function computeUnitNormal(a: Vec3, b: Vec3, c: Vec3): Vec3 {
  const abx = b[0] - a[0];
  const aby = b[1] - a[1];
  const abz = b[2] - a[2];
  const acx = c[0] - a[0];
  const acy = c[1] - a[1];
  const acz = c[2] - a[2];
  const nx = aby * acz - abz * acy;
  const ny = abz * acx - abx * acz;
  const nz = abx * acy - aby * acx;
  const len = Math.hypot(nx, ny, nz);
  if (len < 1e-18 || !Number.isFinite(len)) {
    return [0, 0, 1];
  }
  return [cleanF32(nx / len), cleanF32(ny / len), cleanF32(nz / len)];
}

export class PrimMesh {
  readonly positions: number[] = []; // flat [x, y, z, ...] (already cleanF32)
  readonly normals: number[] = []; // flat [nx, ny, nz, ...] (already cleanF32)
  readonly indices: number[] = [];

  get vertexCount(): number {
    return this.positions.length / 3;
  }

  get triangleCount(): number {
    return this.indices.length / 3;
  }

  pushTri(a: Vec3, b: Vec3, c: Vec3, flipWinding = false): void {
    const p0 = a;
    const p1 = flipWinding ? c : b;
    const p2 = flipWinding ? b : c;
    const n = computeUnitNormal(p0, p1, p2);
    const base = this.positions.length / 3;
    this.positions.push(
      cleanF32(p0[0]), cleanF32(p0[1]), cleanF32(p0[2]),
      cleanF32(p1[0]), cleanF32(p1[1]), cleanF32(p1[2]),
      cleanF32(p2[0]), cleanF32(p2[1]), cleanF32(p2[2]),
    );
    this.normals.push(
      n[0], n[1], n[2],
      n[0], n[1], n[2],
      n[0], n[1], n[2],
    );
    this.indices.push(base, base + 1, base + 2);
  }

  /**
   * Push a CCW quad `(a, b, c, d)` split along `(a, c)` into 2 outward triangles.
   */
  pushQuad(a: Vec3, b: Vec3, c: Vec3, d: Vec3, flipWinding = false): void {
    const p0 = a;
    const p1 = flipWinding ? d : b;
    const p2 = c;
    const p3 = flipWinding ? b : d;
    const n = computeUnitNormal(p0, p1, p2);
    const base = this.positions.length / 3;
    this.positions.push(
      cleanF32(p0[0]), cleanF32(p0[1]), cleanF32(p0[2]),
      cleanF32(p1[0]), cleanF32(p1[1]), cleanF32(p1[2]),
      cleanF32(p2[0]), cleanF32(p2[1]), cleanF32(p2[2]),
      cleanF32(p3[0]), cleanF32(p3[1]), cleanF32(p3[2]),
    );
    this.normals.push(
      n[0], n[1], n[2],
      n[0], n[1], n[2],
      n[0], n[1], n[2],
      n[0], n[1], n[2],
    );
    this.indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
  }

  /**
   * Watertight axis-aligned box in local nm coordinates `[x0..x1] x [y0..y1] x [z0..z1]`.
   */
  addBox(
    x0: number,
    y0: number,
    z0: number,
    x1: number,
    y1: number,
    z1: number,
    xform?: LocalTransform,
  ): void {
    const ax0 = Math.min(x0, x1);
    const ax1 = Math.max(x0, x1);
    const ay0 = Math.min(y0, y1);
    const ay1 = Math.max(y0, y1);
    const az0 = Math.min(z0, z1);
    const az1 = Math.max(z0, z1);
    if (ax1 - ax0 < 100 || ay1 - ay0 < 100 || az1 - az0 < 100) return;

    const ring0: [number, number][] = [
      [ax0, ay0],
      [ax1, ay0],
      [ax1, ay1],
      [ax0, ay1],
    ];
    this.addLoftedRings(
      [
        { z: az0, pts: ring0 },
        { z: az1, pts: ring0 },
      ],
      xform,
    );
  }

  /**
   * Watertight lofted solid from `k >= 2` closed CCW `N`-gon rings at strictly increasing `z`.
   * Caps bottom (`rings[0]`, CW) and top (`rings[k-1]`, CCW), connects adjacent rings with `N` quads.
   * Guaranteed closed 2-manifold (`V - E + F = 2`)!
   */
  addLoftedRings(
    rings: readonly { z: number; pts: readonly [number, number][] }[],
    xform?: LocalTransform,
  ): void {
    const k = rings.length;
    if (k < 2) return;
    const n = rings[0].pts.length;
    if (n < 3) return;
    for (let r = 1; r < k; r++) {
      if (rings[r].pts.length !== n) return;
    }

    const flip = Boolean(xform?.flipWinding);
    const worldRings: Vec3[][] = rings.map((ring) =>
      ring.pts.map(([lx, ly]) => transformLocalNmToWorldM(lx, ly, ring.z, xform)),
    );

    // Bottom cap (CW from +Z -> outward normal -Z)
    const bot = worldRings[0];
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(bot[0], bot[i + 1], bot[i], flip);
    }

    // Side bands
    for (let r = 0; r < k - 1; r++) {
      const lo = worldRings[r];
      const hi = worldRings[r + 1];
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        this.pushQuad(lo[i], lo[j], hi[j], hi[i], flip);
      }
    }

    // Top cap (CCW from +Z -> outward normal +Z)
    const top = worldRings[k - 1];
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(top[0], top[i], top[i + 1], flip);
    }
  }

  /**
   * Watertight N-gon cylinder or beveled cylinder in local nm coordinates.
   */
  addCylinder(
    cx: number,
    cy: number,
    rNm: number,
    z0: number,
    z1: number,
    sides: number,
    xform?: LocalTransform,
    topInsetRatio = 0,
  ): void {
    const r = Math.max(5_000, rNm);
    const az0 = Math.min(z0, z1);
    const az1 = Math.max(z0, z1);
    if (az1 - az0 < 100 || sides < 3) return;

    const makeRing = (rad: number): [number, number][] => {
      const pts: [number, number][] = [];
      for (let i = 0; i < sides; i++) {
        const ang = (i * 2 * Math.PI) / sides;
        pts.push([cx + rad * Math.cos(ang), cy + rad * Math.sin(ang)]);
      }
      return pts;
    };

    if (topInsetRatio > 0 && topInsetRatio < 0.45 && az1 - az0 > 100_000) {
      const zShoulder = az1 - (az1 - az0) * 0.08;
      this.addLoftedRings(
        [
          { z: az0, pts: makeRing(r) },
          { z: zShoulder, pts: makeRing(r) },
          { z: az1, pts: makeRing(r * (1 - topInsetRatio)) },
        ],
        xform,
      );
    } else {
      this.addLoftedRings(
        [
          { z: az0, pts: makeRing(r) },
          { z: az1, pts: makeRing(r) },
        ],
        xform,
      );
    }
  }

  /**
   * Watertight beveled rectangular solid (chamfered bottom/top edges).
   */
  addBeveledBox(
    x0: number,
    y0: number,
    z0: number,
    x1: number,
    y1: number,
    z1: number,
    bevelTopNm: number,
    bevelBotNm: number,
    xform?: LocalTransform,
  ): void {
    const ax0 = Math.min(x0, x1);
    const ax1 = Math.max(x0, x1);
    const ay0 = Math.min(y0, y1);
    const ay1 = Math.max(y0, y1);
    const az0 = Math.min(z0, z1);
    const az1 = Math.max(z0, z1);
    const w = ax1 - ax0;
    const h = ay1 - ay0;
    const dz = az1 - az0;
    if (w < 100 || h < 100 || dz < 100) return;

    const maxBevel = Math.min(w, h) * 0.22;
    const bt = Math.max(0, Math.min(bevelTopNm, maxBevel));
    const bb = Math.max(0, Math.min(bevelBotNm, maxBevel));

    const rectRing = (inset: number): [number, number][] => [
      [ax0 + inset, ay0 + inset],
      [ax1 - inset, ay0 + inset],
      [ax1 - inset, ay1 - inset],
      [ax0 + inset, ay1 - inset],
    ];

    const rings: { z: number; pts: [number, number][] }[] = [];
    if (bb > 1_000 && dz > 40_000) {
      rings.push({ z: az0, pts: rectRing(bb) });
      rings.push({ z: az0 + dz * 0.42, pts: rectRing(0) });
    } else {
      rings.push({ z: az0, pts: rectRing(0) });
    }
    if (bt > 1_000 && dz > 40_000) {
      rings.push({ z: az0 + dz * 0.58, pts: rectRing(0) });
      rings.push({ z: az1, pts: rectRing(bt) });
    } else {
      rings.push({ z: az1, pts: rectRing(0) });
    }

    this.addLoftedRings(rings, xform);
  }

  /**
   * Watertight swept 3D closed tube from `k >= 2` cross-section loops (in local nm).
   * Each cross-section `sections[s]` has `N >= 3` 3D points `[lx, ly, lz]` wound CCW when viewed
   * looking backward along the spine (from `sections[s+1]` toward `sections[s]`).
   */
  addSweptTube(
    sections: readonly (readonly [number, number, number][])[],
    xform?: LocalTransform,
  ): void {
    const k = sections.length;
    if (k < 2) return;
    const n = sections[0].length;
    if (n < 3) return;
    for (let s = 1; s < k; s++) {
      if (sections[s].length !== n) return;
    }

    const flip = Boolean(xform?.flipWinding);
    const worldSecs: Vec3[][] = sections.map((sec) =>
      sec.map(([lx, ly, lz]) => transformLocalNmToWorldM(lx, ly, lz, xform)),
    );

    // Start cap (faces backward along spine)
    const start = worldSecs[0];
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(start[0], start[i + 1], start[i], flip);
    }

    // Connecting side quads
    for (let s = 0; s < k - 1; s++) {
      const a = worldSecs[s];
      const b = worldSecs[s + 1];
      for (let i = 0; i < n; i++) {
        const j = (i + 1) % n;
        this.pushQuad(a[i], a[j], b[j], b[i], flip);
      }
    }

    // End cap (faces forward along spine)
    const end = worldSecs[k - 1];
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(end[0], end[i], end[i + 1], flip);
    }
  }

  /**
   * Watertight closed thick-walled hollow shell (cup/cavity):
   * Closed solid backplate at `back` -> hollow walls to `front` -> open cavity rim at `front`.
   *
   * Parameters are 3D local-nm loops of identical vertex count `N >= 3`, all wound CCW when viewed
   * from the open `front` face looking toward `back`:
   *  - `outerBack[0..N-1]`: outer perimeter at the closed back face
   *  - `outerFront[0..N-1]`: outer perimeter at the open front rim
   *  - `innerFront[0..N-1]`: inner cavity perimeter at the open front rim
   *  - `innerBack[0..N-1]`: inner cavity perimeter at the inside back wall
   *
   * Topology is strictly genus-0 closed 2-manifold (`V - E + F = 2`), every edge shared twice!
   */
  addHollowShell(
    outerBack: readonly [number, number, number][],
    outerFront: readonly [number, number, number][],
    innerFront: readonly [number, number, number][],
    innerBack: readonly [number, number, number][],
    xform?: LocalTransform,
  ): void {
    const n = outerBack.length;
    if (
      n < 3 ||
      outerFront.length !== n ||
      innerFront.length !== n ||
      innerBack.length !== n
    ) {
      return;
    }

    const flip = Boolean(xform?.flipWinding);
    const ob = outerBack.map(([x, y, z]) => transformLocalNmToWorldM(x, y, z, xform));
    const of = outerFront.map(([x, y, z]) => transformLocalNmToWorldM(x, y, z, xform));
    const inf = innerFront.map(([x, y, z]) => transformLocalNmToWorldM(x, y, z, xform));
    const inb = innerBack.map(([x, y, z]) => transformLocalNmToWorldM(x, y, z, xform));

    // 1. Closed outer back cap (faces -front -> CW)
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(ob[0], ob[i + 1], ob[i], flip);
    }

    // 2. Outer shell walls (ob -> of, outward normals)
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      this.pushQuad(ob[i], ob[j], of[j], of[i], flip);
    }

    // 3. Front annular rim (of -> inf, faces +front)
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      this.pushQuad(of[i], of[j], inf[j], inf[i], flip);
    }

    // 4. Inner cavity walls (inf -> inb, normals pointing INTO cavity = outward from solid metal)
    for (let i = 0; i < n; i++) {
      const j = (i + 1) % n;
      this.pushQuad(inf[i], inf[j], inb[j], inb[i], flip);
    }

    // 5. Inner cavity back wall cap (faces +front -> CCW)
    for (let i = 1; i < n - 1; i++) {
      this.pushTri(inb[0], inb[i], inb[i + 1], flip);
    }
  }

  /**
   * Watertight extruded world-space polygon prism with optional cutouts over `[z0Nm, z1Nm]`.
   * Exact BigInt hole-joining + ear-clipping ensures every edge is shared by exactly 2 triangles.
   */
  addWorldPolygonPrism(
    outerPoly: readonly Pt2[],
    cutouts: readonly Pt2[][],
    z0Nm: number,
    z1Nm: number,
  ): void {
    const outer = normalizeCcw(outerPoly);
    if (outer.length < 3 || polygonArea2x(outer) === 0n) return;
    const az0 = Math.min(z0Nm, z1Nm);
    const az1 = Math.max(z0Nm, z1Nm);
    if (az1 - az0 < 100) return;

    const validCutouts = cutouts
      .map((c) => normalizeCcw(c))
      .filter((c) => c.length >= 3 && polygonArea2x(c) > 0n);

    const merged = joinHolesIntoOuter(outer, validCutouts);
    const tris = triangulateCcw(merged);
    if (tris.length === 0) return;

    const zBot = nmToM(az0);
    const zTop = nmToM(az1);

    // Top (+Z) and Bottom (-Z) caps
    for (const [i0, i1, i2] of tris) {
      const p0 = merged[i0];
      const p1 = merged[i1];
      const p2 = merged[i2];
      const aT: Vec3 = [nmToM(p0[0]), nmToM(p0[1]), zTop];
      const bT: Vec3 = [nmToM(p1[0]), nmToM(p1[1]), zTop];
      const cT: Vec3 = [nmToM(p2[0]), nmToM(p2[1]), zTop];
      this.pushTri(aT, bT, cT);

      const aB: Vec3 = [nmToM(p0[0]), nmToM(p0[1]), zBot];
      const bB: Vec3 = [nmToM(p1[0]), nmToM(p1[1]), zBot];
      const cB: Vec3 = [nmToM(p2[0]), nmToM(p2[1]), zBot];
      this.pushTri(aB, cB, bB);
    }

    // Outer perimeter side walls
    const n = outer.length;
    for (let i = 0; i < n; i++) {
      const p0 = outer[i];
      const p1 = outer[(i + 1) % n];
      this.pushQuad(
        [nmToM(p0[0]), nmToM(p0[1]), zBot],
        [nmToM(p1[0]), nmToM(p1[1]), zBot],
        [nmToM(p1[0]), nmToM(p1[1]), zTop],
        [nmToM(p0[0]), nmToM(p0[1]), zTop],
      );
    }

    // Inner cutout side walls (normals pointing inward into the void)
    for (const cut of validCutouts) {
      const cn = cut.length;
      for (let i = 0; i < cn; i++) {
        const p0 = cut[i];
        const p1 = cut[(i + 1) % cn];
        this.pushQuad(
          [nmToM(p1[0]), nmToM(p1[1]), zBot],
          [nmToM(p0[0]), nmToM(p0[1]), zBot],
          [nmToM(p0[0]), nmToM(p0[1]), zTop],
          [nmToM(p1[0]), nmToM(p1[1]), zTop],
        );
      }
    }
  }

  /**
   * Fast shared-vertex copper pour sheet with antipad cutouts for 3D layer inspection.
   * Strips collinear & sub-35 um curve vertices and uses incremental AABB-culled ear-clipping
   * so dense multi-hole KiCad pours triangulate in milliseconds and stay lean on mobile.
   */
  addWorldCopperPourSheet(
    outerPoly: readonly Pt2[],
    cutouts: readonly Pt2[][],
    z0Nm: number,
    z1Nm: number,
  ): void {
    const outer = stripCollinearCcw(outerPoly, 35_000);
    if (outer.length < 3 || polygonArea2x(outer) === 0n) return;
    const az0 = Math.min(z0Nm, z1Nm);
    const az1 = Math.max(z0Nm, z1Nm);
    if (az1 - az0 < 100) return;

    const validCutouts: Pt2[][] = [];
    for (const cut of cutouts) {
      const c = stripCollinearCcw(cut, 35_000);
      if (c.length >= 3 && polygonArea2x(c) > 0n) {
        validCutouts.push(c);
      }
    }

    // Cap extreme hole counts only on pathological imported planes (>200 holes)
    const boundedCutouts =
      validCutouts.length > 200
        ? [...validCutouts]
            .sort((a, b) => {
              const aa = polygonArea2x(a);
              const bb = polygonArea2x(b);
              return bb > aa ? 1 : bb < aa ? -1 : 0;
            })
            .slice(0, 200)
        : validCutouts;

    const merged = joinHolesIntoOuter(outer, boundedCutouts);
    const tris = triangulateFastCcw(merged);
    if (tris.length === 0) return;

    const zMid = nmToM(Math.round((az0 + az1) * 0.5));
    const nVerts = merged.length;
    const base = this.positions.length / 3;
    for (let i = 0; i < nVerts; i++) {
      const p = merged[i];
      this.positions.push(nmToM(p[0]), nmToM(p[1]), zMid);
      this.normals.push(0, 0, 1);
    }

    for (const [i0, i1, i2] of tris) {
      this.indices.push(base + i0, base + i1, base + i2);
    }
  }

  /**
   * Compact shared-vertex circular copper pad disc (used for via annular pads
   * across multi-layer 4L/6L/8L stackups to keep 3D HTML bundles lean and fast on mobile).
   */
  addWorldCopperDisc(
    cxNm: number,
    cyNm: number,
    rNm: number,
    zNm: number,
    sides = 8,
  ): void {
    const r = Math.max(20_000, rNm);
    const z = nmToM(zNm);
    const base = this.positions.length / 3;
    for (let i = 0; i < sides; i++) {
      const ang = (i * 2 * Math.PI) / sides;
      const x = nmToM(Math.round(cxNm + r * Math.cos(ang)));
      const y = nmToM(Math.round(cyNm + r * Math.sin(ang)));
      this.positions.push(x, y, z);
      this.normals.push(0, 0, 1);
    }
    for (let i = 1; i < sides - 1; i++) {
      this.indices.push(base, base + i, base + i + 1);
    }
  }

  /**
   * Compact 4-vertex / 2-triangle indexed copper track quad at exact elevation `zNm`.
   */
  addWorldCopperTrackQuad(
    a: Pt2,
    b: Pt2,
    widthNm: number,
    zNm: number,
  ): void {
    const hw = Math.max(25_000, Math.round(widthNm * 0.5));
    const dx = b[0] - a[0];
    const dy = b[1] - a[1];
    const len = Math.hypot(dx, dy);
    if (len < 100) {
      this.addWorldCopperDisc(a[0], a[1], hw, zNm, 6);
      return;
    }
    const ux = dx / len;
    const uy = dy / len;
    const px = Math.round(-uy * hw);
    const py = Math.round(ux * hw);
    const ex = Math.round(ux * hw * 0.45);
    const ey = Math.round(uy * hw * 0.45);
    const ax = a[0] - ex;
    const ay = a[1] - ey;
    const bx = b[0] + ex;
    const by = b[1] + ey;
    const z = nmToM(zNm);
    const base = this.positions.length / 3;
    this.positions.push(
      nmToM(ax - px), nmToM(ay - py), z,
      nmToM(bx - px), nmToM(by - py), z,
      nmToM(bx + px), nmToM(by + py), z,
      nmToM(ax + px), nmToM(ay + py), z,
    );
    this.normals.push(
      0, 0, 1,
      0, 0, 1,
      0, 0, 1,
      0, 0, 1,
    );
    this.indices.push(base, base + 1, base + 2, base, base + 2, base + 3);
  }
}
