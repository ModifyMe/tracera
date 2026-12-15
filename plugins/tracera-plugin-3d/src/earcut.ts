/**
 * Exact, self-contained Morton Z-order Earcut polygon triangulator for multi-hole
 * and self-touching keyhole-bridged copper pours (e.g., KiCad `(filled_polygon ...)`).
 *
 * - Zero lossy vertex simplification: preserves exact keyhole bridge vertex pairs.
 * - O(n log n) Morton Z-order spatial indexing for 10,000+ vertex pours.
 * - Handles arbitrary holes, collinear segments, duplicate bridge vertices,
 *   local intersection curing, and diagonal polygon splitting.
 * - Outputs strictly CCW triangles (`cross(a, b, c) > 0`, outward `+Z` normal).
 */

import { Pt2 } from "./ir.ts";

interface ENode {
  i: number;
  x: number;
  y: number;
  prev: ENode;
  next: ENode;
  z: number;
  prevZ: ENode | null;
  nextZ: ENode | null;
  steiner: boolean;
}

function createNode(i: number, x: number, y: number): ENode {
  const n = {
    i,
    x,
    y,
    prev: null as unknown as ENode,
    next: null as unknown as ENode,
    z: 0,
    prevZ: null,
    nextZ: null,
    steiner: false,
  };
  n.prev = n;
  n.next = n;
  return n;
}

function insertNode(i: number, x: number, y: number, last: ENode | null): ENode {
  const p = createNode(i, x, y);
  if (!last) {
    p.prev = p;
    p.next = p;
  } else {
    p.next = last.next;
    p.prev = last;
    last.next.prev = p;
    last.next = p;
  }
  return p;
}

function removeNode(p: ENode): void {
  p.next.prev = p.prev;
  p.prev.next = p.next;
  if (p.prevZ) p.prevZ.nextZ = p.nextZ;
  if (p.nextZ) p.nextZ.prevZ = p.prevZ;
}

function ringSignedArea(pts: readonly Pt2[]): number {
  let sum = 0;
  const n = pts.length;
  for (let i = 0, j = n - 1; i < n; j = i++) {
    sum += (pts[j][0] - pts[i][0]) * (pts[i][1] + pts[j][1]);
  }
  return sum;
}

/**
 * Signed area of triangle (p, q, r) in Earcut convention:
 * `< 0` means strictly CCW in standard Cartesian (+X right, +Y up).
 */
function area(p: ENode, q: ENode, r: ENode): number {
  return (q.y - p.y) * (r.x - q.x) - (q.x - p.x) * (r.y - q.y);
}

function equals(p1: ENode, p2: ENode): boolean {
  return p1.x === p2.x && p1.y === p2.y;
}

function sign(num: number): number {
  return num > 0 ? 1 : num < 0 ? -1 : 0;
}

function onSegment(p: ENode, q: ENode, r: ENode): boolean {
  return (
    q.x <= Math.max(p.x, r.x) &&
    q.x >= Math.min(p.x, r.x) &&
    q.y <= Math.max(p.y, r.y) &&
    q.y >= Math.min(p.y, r.y)
  );
}

function intersects(p1: ENode, q1: ENode, p2: ENode, q2: ENode): boolean {
  const o1 = sign(area(p1, q1, p2));
  const o2 = sign(area(p1, q1, q2));
  const o3 = sign(area(p2, q2, p1));
  const o4 = sign(area(p2, q2, q1));
  if (o1 !== o2 && o3 !== o4) return true;
  if (o1 === 0 && onSegment(p1, p2, q1)) return true;
  if (o2 === 0 && onSegment(p1, q2, q1)) return true;
  if (o3 === 0 && onSegment(p2, p1, q2)) return true;
  if (o4 === 0 && onSegment(p2, q1, q2)) return true;
  return false;
}

function intersectsPolygon(a: ENode, b: ENode): boolean {
  let p = a;
  do {
    if (
      p.i !== a.i &&
      p.next.i !== a.i &&
      p.i !== b.i &&
      p.next.i !== b.i &&
      intersects(p, p.next, a, b)
    ) {
      return true;
    }
    p = p.next;
  } while (p !== a);
  return false;
}

function locallyInside(a: ENode, b: ENode): boolean {
  return area(a.prev, a, a.next) < 0
    ? area(a, b, a.next) >= 0 && area(a, a.prev, b) >= 0
    : area(a, b, a.prev) < 0 || area(a, a.next, b) < 0;
}

function middleInside(a: ENode, b: ENode): boolean {
  let p = a;
  let inside = false;
  const px = (a.x + b.x) * 0.5;
  const py = (a.y + b.y) * 0.5;
  do {
    if (
      p.y > py !== p.next.y > py &&
      p.next.y !== p.y &&
      px < ((p.next.x - p.x) * (py - p.y)) / (p.next.y - p.y) + p.x
    ) {
      inside = !inside;
    }
    p = p.next;
  } while (p !== a);
  return inside;
}

function pointInTriangle(
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
  px: number,
  py: number,
): boolean {
  return (
    (cx - px) * (ay - py) >= (ax - px) * (cy - py) &&
    (ax - px) * (by - py) >= (bx - px) * (ay - py) &&
    (bx - px) * (cy - py) >= (cx - px) * (by - py)
  );
}

function pointInTriangleExceptFirst(
  ax: number,
  ay: number,
  bx: number,
  by: number,
  cx: number,
  cy: number,
  px: number,
  py: number,
): boolean {
  return !(ax === px && ay === py) && pointInTriangle(ax, ay, bx, by, cx, cy, px, py);
}

function zOrder(x: number, y: number, minX: number, minY: number, invSize: number): number {
  let ix = ((x - minX) * invSize) | 0;
  let iy = ((y - minY) * invSize) | 0;
  ix = (ix | (ix << 8)) & 0x00ff00ff;
  ix = (ix | (ix << 4)) & 0x0f0f0f0f;
  ix = (ix | (ix << 2)) & 0x33333333;
  ix = (ix | (ix << 1)) & 0x55555555;
  iy = (iy | (iy << 8)) & 0x00ff00ff;
  iy = (iy | (iy << 4)) & 0x0f0f0f0f;
  iy = (iy | (iy << 2)) & 0x33333333;
  iy = (iy | (iy << 1)) & 0x55555555;
  return ix | (iy << 1);
}

function sortLinked(list: ENode | null): ENode | null {
  let inSize = 1;
  let numMerges: number;
  do {
    let p = list;
    list = null;
    let tail: ENode | null = null;
    numMerges = 0;

    while (p) {
      numMerges++;
      let q: ENode | null = p;
      let pSize = 0;
      for (let i = 0; i < inSize; i++) {
        pSize++;
        q = q.nextZ;
        if (!q) break;
      }
      let qSize = inSize;

      while (pSize > 0 || (qSize > 0 && q)) {
        let e: ENode;
        if (pSize !== 0 && (qSize === 0 || !q || p!.z <= q.z)) {
          e = p!;
          p = p!.nextZ;
          pSize--;
        } else {
          e = q!;
          q = q!.nextZ;
          qSize--;
        }
        if (tail) tail.nextZ = e;
        else list = e;
        e.prevZ = tail;
        tail = e;
      }
      p = q;
    }
    if (tail) tail.nextZ = null;
    inSize *= 2;
  } while (numMerges > 1);

  return list;
}

function indexCurve(start: ENode, minX: number, minY: number, invSize: number): void {
  let p = start;
  do {
    if (p.z === 0) p.z = zOrder(p.x, p.y, minX, minY, invSize);
    p.prevZ = p.prev;
    p.nextZ = p.next;
    p = p.next;
  } while (p !== start);
  p.prevZ!.nextZ = null;
  p.prevZ = null;
  sortLinked(p);
}

function filterPoints(start: ENode | null, end?: ENode | null): ENode | null {
  if (!start) return start;
  if (!end) end = start;
  let p = start;
  let again: boolean;
  do {
    again = false;
    if (!p.steiner && (equals(p, p.next) || area(p.prev, p, p.next) === 0)) {
      removeNode(p);
      p = end = p.prev;
      if (p === p.next) break;
      again = true;
    } else {
      p = p.next;
    }
  } while (again || p !== end);
  return end;
}

function isEar(ear: ENode): boolean {
  const a = ear.prev;
  const b = ear;
  const c = ear.next;
  if (area(a, b, c) >= 0) return false;

  const ax = a.x, bx = b.x, cx = c.x;
  const ay = a.y, by = b.y, cy = c.y;
  const x0 = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
  const y0 = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
  const x1 = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
  const y1 = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);

  let p = c.next;
  while (p !== a) {
    if (
      p.x >= x0 &&
      p.x <= x1 &&
      p.y >= y0 &&
      p.y <= y1 &&
      pointInTriangleExceptFirst(ax, ay, bx, by, cx, cy, p.x, p.y) &&
      area(p.prev, p, p.next) >= 0
    ) {
      return false;
    }
    p = p.next;
  }
  return true;
}

function isEarHashed(ear: ENode, minX: number, minY: number, invSize: number): boolean {
  const a = ear.prev;
  const b = ear;
  const c = ear.next;
  if (area(a, b, c) >= 0) return false;

  const ax = a.x, bx = b.x, cx = c.x;
  const ay = a.y, by = b.y, cy = c.y;
  const x0 = ax < bx ? (ax < cx ? ax : cx) : (bx < cx ? bx : cx);
  const y0 = ay < by ? (ay < cy ? ay : cy) : (by < cy ? by : cy);
  const x1 = ax > bx ? (ax > cx ? ax : cx) : (bx > cx ? bx : cx);
  const y1 = ay > by ? (ay > cy ? ay : cy) : (by > cy ? by : cy);

  const minZ = zOrder(x0, y0, minX, minY, invSize);
  const maxZ = zOrder(x1, y1, minX, minY, invSize);

  let p = ear.prevZ;
  let n = ear.nextZ;

  while (p && p.z >= minZ && n && n.z <= maxZ) {
    if (
      p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1 &&
      p !== a && p !== c &&
      pointInTriangleExceptFirst(ax, ay, bx, by, cx, cy, p.x, p.y) &&
      area(p.prev, p, p.next) >= 0
    ) return false;
    p = p.prevZ;

    if (
      n.x >= x0 && n.x <= x1 && n.y >= y0 && n.y <= y1 &&
      n !== a && n !== c &&
      pointInTriangleExceptFirst(ax, ay, bx, by, cx, cy, n.x, n.y) &&
      area(n.prev, n, n.next) >= 0
    ) return false;
    n = n.nextZ;
  }

  while (p && p.z >= minZ) {
    if (
      p.x >= x0 && p.x <= x1 && p.y >= y0 && p.y <= y1 &&
      p !== a && p !== c &&
      pointInTriangleExceptFirst(ax, ay, bx, by, cx, cy, p.x, p.y) &&
      area(p.prev, p, p.next) >= 0
    ) return false;
    p = p.prevZ;
  }

  while (n && n.z <= maxZ) {
    if (
      n.x >= x0 && n.x <= x1 && n.y >= y0 && n.y <= y1 &&
      n !== a && n !== c &&
      pointInTriangleExceptFirst(ax, ay, bx, by, cx, cy, n.x, n.y) &&
      area(n.prev, n, n.next) >= 0
    ) return false;
    n = n.nextZ;
  }

  return true;
}

function splitPolygon(a: ENode, b: ENode): ENode {
  const a2 = createNode(a.i, a.x, a.y);
  const b2 = createNode(b.i, b.x, b.y);
  const an = a.next;
  const bp = b.prev;

  a.next = b;
  b.prev = a;

  a2.next = an;
  an.prev = a2;

  b2.next = a2;
  a2.prev = b2;

  bp.next = b2;
  b2.prev = bp;

  return b2;
}

function isValidDiagonal(a: ENode, b: ENode): boolean {
  return (
    a.next.i !== b.i &&
    a.prev.i !== b.i &&
    !intersectsPolygon(a, b) &&
    ((locallyInside(a, b) &&
      locallyInside(b, a) &&
      middleInside(a, b) &&
      (area(a.prev, a, b.prev) !== 0 || area(a, b.prev, b) !== 0)) ||
      (equals(a, b) &&
        area(a.prev, a, a.next) > 0 &&
        area(b.prev, b, b.next) > 0))
  );
}

function cureLocalIntersections(start: ENode, triangles: number[]): ENode {
  let p = start;
  do {
    const a = p.prev;
    const b = p.next.next;
    if (
      !equals(a, b) &&
      intersects(a, p, p.next, b) &&
      locallyInside(a, b) &&
      locallyInside(b, a)
    ) {
      triangles.push(a.i, p.i, b.i);
      removeNode(p);
      removeNode(p.next);
      p = start = b;
    }
    p = p.next;
  } while (p !== start);
  return filterPoints(p) ?? p;
}

function splitEarcut(
  start: ENode,
  triangles: number[],
  minX: number,
  minY: number,
  invSize: number,
): void {
  let a = start;
  do {
    let b = a.next.next;
    while (b !== a.prev) {
      if (a.i !== b.i && isValidDiagonal(a, b)) {
        let c = splitPolygon(a, b);
        a = filterPoints(a, a.next)!;
        c = filterPoints(c, c.next)!;
        earcutLinked(a, triangles, minX, minY, invSize, 0);
        earcutLinked(c, triangles, minX, minY, invSize, 0);
        return;
      }
      b = b.next;
    }
    a = a.next;
  } while (a !== start);
}

function earcutLinked(
  ear: ENode | null,
  triangles: number[],
  minX: number,
  minY: number,
  invSize: number,
  pass: number,
): void {
  if (!ear) return;
  if (!pass && invSize) indexCurve(ear, minX, minY, invSize);

  let stop = ear;
  while (ear.prev !== ear.next) {
    const prev = ear.prev;
    const next = ear.next;

    if (invSize ? isEarHashed(ear, minX, minY, invSize) : isEar(ear)) {
      triangles.push(prev.i, ear.i, next.i);
      removeNode(ear);
      ear = next.next;
      stop = next.next;
      continue;
    }

    ear = next;
    if (ear === stop) {
      if (!pass) {
        earcutLinked(filterPoints(ear), triangles, minX, minY, invSize, 1);
      } else if (pass === 1) {
        ear = cureLocalIntersections(filterPoints(ear)!, triangles);
        earcutLinked(ear, triangles, minX, minY, invSize, 2);
      } else if (pass === 2) {
        splitEarcut(ear, triangles, minX, minY, invSize);
      }
      break;
    }
  }
}

function sectorContainsSector(m: ENode, p: ENode): boolean {
  return area(m.prev, m, p.prev) < 0 && area(p.next, m, m.next) < 0;
}

function findHoleBridge(hole: ENode, outerNode: ENode): ENode | null {
  let p = outerNode;
  const hx = hole.x;
  const hy = hole.y;
  let qx = -Infinity;
  let m: ENode | null = null;

  if (equals(hole, p)) return p;
  do {
    if (equals(hole, p.next)) return p.next;
    if (hy <= p.y && hy >= p.next.y && p.next.y !== p.y) {
      const x = p.x + ((hy - p.y) * (p.next.x - p.x)) / (p.next.y - p.y);
      if (x <= hx && x > qx) {
        qx = x;
        m = p.x < p.next.x ? p : p.next;
        if (x === hx) return m;
      }
    }
    p = p.next;
  } while (p !== outerNode);

  if (!m) return null;

  const stop = m;
  const mx = m.x;
  const my = m.y;
  let tanMin = Infinity;

  p = m;
  do {
    if (
      hx >= p.x &&
      p.x >= mx &&
      hx !== p.x &&
      pointInTriangle(hy < my ? hx : qx, hy, mx, my, hy < my ? qx : hx, hy, p.x, p.y)
    ) {
      const tan = Math.abs(hy - p.y) / (hx - p.x);
      if (
        locallyInside(p, hole) &&
        (tan < tanMin ||
          (tan === tanMin && (p.x > m.x || (p.x === m.x && sectorContainsSector(m, p)))))
      ) {
        m = p;
        tanMin = tan;
      }
    }
    p = p.next;
  } while (p !== stop);

  return m;
}

function getLeftmost(start: ENode): ENode {
  let p = start;
  let leftmost = start;
  do {
    if (p.x < leftmost.x || (p.x === leftmost.x && p.y < leftmost.y)) {
      leftmost = p;
    }
    p = p.next;
  } while (p !== start);
  return leftmost;
}

function eliminateHole(hole: ENode, outerNode: ENode): ENode {
  const bridge = findHoleBridge(hole, outerNode);
  if (!bridge) return outerNode;
  const bridgeReverse = splitPolygon(bridge, hole);
  filterPoints(bridgeReverse, bridgeReverse.next);
  return filterPoints(bridge, bridge.next) ?? outerNode;
}

function buildRingList(
  pts: readonly Pt2[],
  baseIdx: number,
  wantPositiveSignedArea: boolean,
): ENode | null {
  const n = pts.length;
  if (n < 3) return null;
  const sa = ringSignedArea(pts);
  if (sa === 0) return null;
  const sameOrder = wantPositiveSignedArea ? sa > 0 : sa < 0;

  let last: ENode | null = null;
  if (sameOrder) {
    for (let i = 0; i < n; i++) {
      last = insertNode(baseIdx + i, pts[i][0], pts[i][1], last);
    }
  } else {
    for (let i = n - 1; i >= 0; i--) {
      last = insertNode(baseIdx + i, pts[i][0], pts[i][1], last);
    }
  }
  if (last && equals(last, last.next)) {
    removeNode(last);
    last = last.next;
  }
  return last;
}

export interface EarcutResult {
  vertices: Pt2[];
  indices: number[]; // flat triplets [i0, i1, i2, ...], strictly CCW (+Z normal)
}

/**
 * Triangulate an arbitrary 2D polygon with optional holes (including self-touching
 * keyhole-bridged KiCad filled zones) into exact CCW triangles.
 */
export function earcutPolygon(
  outer: readonly Pt2[],
  holes: readonly (readonly Pt2[])[] = [],
): EarcutResult {
  if (outer.length < 3) return { vertices: [], indices: [] };

  const vertices: Pt2[] = [];
  for (let i = 0; i < outer.length; i++) {
    vertices.push([outer[i][0], outer[i][1]]);
  }

  // Outer ring wants positive Earcut signedArea (CCW in +X right, +Y up)
  let outerNode = buildRingList(outer, 0, true);
  if (!outerNode || outerNode.next === outerNode.prev) {
    return { vertices: [], indices: [] };
  }

  // Build hole lists (negative Earcut signedArea = CW in +X right, +Y up) and eliminate left-to-right
  const holeQueue: ENode[] = [];
  for (const h of holes) {
    if (h.length < 3) continue;
    const base = vertices.length;
    for (let i = 0; i < h.length; i++) {
      vertices.push([h[i][0], h[i][1]]);
    }
    const list = buildRingList(h, base, false);
    if (list) {
      if (list === list.next) list.steiner = true;
      holeQueue.push(getLeftmost(list));
    }
  }

  if (holeQueue.length > 0) {
    holeQueue.sort((a, b) => a.x - b.x || a.y - b.y);
    for (let i = 0; i < holeQueue.length; i++) {
      outerNode = eliminateHole(holeQueue[i], outerNode);
    }
  }

  // Compute bounding box for Z-order hashing when vertex count > 80
  let minX = Infinity;
  let minY = Infinity;
  let maxX = -Infinity;
  let maxY = -Infinity;
  let invSize = 0;

  if (vertices.length > 80) {
    for (let i = 0; i < outer.length; i++) {
      const x = outer[i][0];
      const y = outer[i][1];
      if (x < minX) minX = x;
      if (y < minY) minY = y;
      if (x > maxX) maxX = x;
      if (y > maxY) maxY = y;
    }
    invSize = Math.max(maxX - minX, maxY - minY);
    invSize = invSize !== 0 ? 32767 / invSize : 0;
  }

  const indices: number[] = [];
  earcutLinked(filterPoints(outerNode), indices, minX, minY, invSize, 0);
  return { vertices, indices };
}
