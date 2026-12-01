// rubiks-cube-solver v7 — two-phase Kociemba solver (written from scratch).
// Phase A: solve cube + inverse (maxCand 20000). Phase B: for cubes stuck
// above 19 moves, try whole-cube rotations 2 (direct + inverse) and 8
// (direct, only if still >= 20). Phase C: rotation 12 for cubes at 18.
// Budgets are node counts only — never the wall clock — so two runs are
// byte-identical. No dependencies, no network, no clock reads.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// rubiks-cube-solver v7 — two-phase solver written from scratch in this session.
// Design (own): cubie model + pruning-table IDA* in two phases.
//  Phase 1: reach the <U,D,R2,L2,F2,B2> subgroup (twist/flip/slice all zero) with
//    h1 = max(twistDist, flipDist, sliceDist) from BFS tables built at startup.
//  Phase 2: optimal-ish IDA* inside the subgroup with h2 = max of three EXACT
//    subproblem distances (corner-perm 40320, non-slice-edge-perm 40320, slice-edge
//    perm 24) — stronger than classic pruning tables, so each phase-1 candidate
//    is resolved cheaply and many candidates can be tried.
//  Also solves the inverse cube (different search tree) and keeps the shorter.
//  Budgets are node counts only — never the wall clock — so two runs are
//  byte-identical. No dependencies, no network, no clock reads.

const FACES = 'URFDLB';
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const INV_POW = [2, 1, 0];
const invMove = (m) => (m - (m % 3)) + INV_POW[m % 3];

// The six clockwise quarter turns as cubie permutations (Kociemba's canonical
// cubie model: cp[to] = cubie now at position `to` came from cp[to]; co/eo the
// orientation change). Phase-2 moves: U,U2,U',D,D2,D',R2,L2,F2,B2.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];
const P2MOVES = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16]; // U U2 U' D D2 D' R2 L2 F2 B2

function composeMove(a, b) {
  // move that applies a, then b
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = a.cp[b.cp[to]]; co[to] = (a.co[b.cp[to]] + b.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = a.ep[b.ep[to]]; eo[to] = (a.eo[b.ep[to]] + b.eo[to]) % 2; }
  return { cp, co, ep, eo };
}
// All 18 moves (face*3+power: 0 quarter, 1 half, 2 counter-quarter).
const MOVE18 = [];
for (let f = 0; f < 6; f++) {
  let cur = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
  for (let p = 0; p < 3; p++) { cur = composeMove(cur, BASIC[f]); MOVE18.push(cur); }
}

// ---- facelet layout (Kociemba order U,R,F,D,L,B, 9 facelets each) ----
const f = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [f('U', 9), f('R', 1), f('F', 3)], [f('U', 7), f('F', 1), f('L', 3)],
  [f('U', 1), f('L', 1), f('B', 3)], [f('U', 3), f('B', 1), f('R', 3)],
  [f('D', 3), f('F', 9), f('R', 7)], [f('D', 1), f('L', 9), f('F', 7)],
  [f('D', 7), f('B', 9), f('L', 7)], [f('D', 9), f('R', 9), f('B', 7)],
];
const EDGE_FACELET = [
  [f('U', 6), f('R', 2)], [f('U', 8), f('F', 2)], [f('U', 4), f('L', 2)], [f('U', 2), f('B', 2)],
  [f('D', 6), f('R', 8)], [f('D', 2), f('F', 8)], [f('D', 4), f('L', 8)], [f('D', 8), f('B', 8)],
  [f('F', 6), f('R', 4)], [f('F', 4), f('L', 6)], [f('B', 6), f('L', 4)], [f('B', 4), f('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function newCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}
function cloneCube(c) {
  return { cp: c.cp.slice(), co: c.co.slice(), ep: c.ep.slice(), eo: c.eo.slice() };
}
function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = newCube();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j); c.cp[i] = j; c.co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]]; const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j); c.ep[i] = j; c.eo[i] = o;
  }
  if (cubeToFacelets(c) !== s) return null;
  return c;
}
function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  return out.join('');
}
function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}
function applyMove(c, m) {
  const M = MOVE18[m];
  const cp = new Array(8); const co = new Array(8);
  const ep = new Array(12); const eo = new Array(12);
  for (let to = 0; to < 8; to++) { cp[to] = c.cp[M.cp[to]]; co[to] = (c.co[M.cp[to]] + M.co[to]) % 3; }
  for (let to = 0; to < 12; to++) { ep[to] = c.ep[M.ep[to]]; eo[to] = (c.eo[M.ep[to]] + M.eo[to]) % 2; }
  c.cp = cp; c.co = co; c.ep = ep; c.eo = eo;
  return c;
}
function applyMoves(c, moves) { for (const m of moves) applyMove(c, m); return c; }
function invertCube(c) {
  const inv = newCube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = (2 - c.eo[i]) % 2; }
  return inv;
}
function invertMoves(moves) {
  const out = new Array(moves.length);
  for (let i = 0; i < moves.length; i++) out[i] = invMove(moves[moves.length - 1 - i]);
  return out;
}

function simplifyMoves(moves) {
  // merge consecutive same-face moves (quarter turns add mod 4; 0 drops out)
  const out = [];
  for (const m of moves) {
    const top = out[out.length - 1];
    if (top !== undefined && (top / 3 | 0) === (m / 3 | 0)) {
      const sum = ((top % 3) + 1 + ((m % 3) + 1)) % 4;
      out.pop();
      if (sum !== 0) out.push((m - (m % 3)) + sum - 1);
    } else out.push(m);
  }
  return out;
}
const POW3 = [1, 3, 9, 27, 81, 243, 729];
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const CNK = [];
for (let n = 0; n <= 12; n++) {
  CNK.push([]);
  for (let k = 0; k <= 4; k++) CNK[n][k] = (k > n) ? 0 : (k === 0 ? 1 : CNK[n - 1][k - 1] + (CNK[n - 1][k] ?? 0));
}
function twistIndex(co) {
  let idx = 0;
  for (let i = 0; i < 7; i++) idx += co[i] * POW3[i];
  return idx;
}
function flipIndex(eo) {
  let idx = 0;
  for (let i = 0; i < 11; i++) idx += eo[i] * (1 << i);
  return idx;
}
function sliceIndex(ep) {
  // rank of the 4 slice-edge positions (ep >= 8) among 12 slots, flipped so
  // the solved state (slice edges at positions 8..11) is index 0
  let idx = 0; let k = 0;
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) { idx += CNK[i][k + 1]; k++; }
  }
  return 494 - idx;
}
function permRank(seq) {
  // factorial number system rank of a permutation of 0..n-1
  const n = seq.length;
  let idx = 0;
  for (let i = 0; i < n - 1; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (seq[j] < seq[i]) smaller++;
    idx += smaller * FACT[n - 1 - i];
  }
  return idx;
}
function cornerPermIndex(cp) { return permRank(cp); }
function edge8PermIndex(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] < 8) seq.push(ep[i]);
  return permRank(seq);
}
function sliceEdgePermIndex(ep) {
  const seq = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) seq.push(ep[i] - 8);
  return permRank(seq);
}

// ---- decoding helpers for table construction ----
function decodeTwist(idx) {
  const co = new Array(8).fill(0);
  let sum = 0;
  for (let i = 0; i < 7; i++) { co[i] = idx % 3; idx = (idx / 3) | 0; sum += co[i]; }
  co[7] = (3 - (sum % 3)) % 3;
  return co;
}
function decodeFlip(idx) {
  const eo = new Array(12).fill(0);
  let sum = 0;
  for (let i = 0; i < 11; i++) { eo[i] = idx & 1; idx >>= 1; sum += eo[i]; }
  eo[11] = sum % 2;
  return eo;
}
function decodeSlice(idx) {
  // inverse of sliceIndex: positions p0<p1<p2<p3 with
  // 494 - idx = C(p0,1)+C(p1,2)+C(p2,3)+C(p3,4)
  let rem = 494 - idx;
  const pos = [];
  let upper = 11;
  for (let k = 4; k >= 1; k--) {
    let p = upper;
    while (p >= 0 && CNK[p][k] > rem) p--;
    pos.unshift(p);
    rem -= CNK[p][k];
    upper = p - 1;
  }
  return pos;
}
function decodePerm(idx, n) {
  const seq = [];
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const q = (idx / f) | 0;
    idx -= q * f;
    seq.push(avail.splice(q, 1)[0]);
  }
  return seq;
}

// ---- pruning tables (BFS from solved over coordinate graphs) ----
function bfs(size, neighbors, dist) {
  dist.fill(-1);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = dist[s] + 1;
    const base = s * neighbors.stride;
    for (let k = 0; k < neighbors.stride; k++) {
      const t = neighbors.table[base + k];
      if (dist[t] < 0) { dist[t] = d; queue[tail++] = t; }
    }
  }
  return dist;
}

function bfsPair(n1, n2, moveA, moveB, stride) {
  // BFS over the product graph: state = a*n2+b, move k sends it to
  // moveA[a*stride+k]*n2 + moveB[b*stride+k]. Distances are exact for the
  // pair subproblem, hence admissible and much stronger than max of singles.
  const size = n1 * n2;
  const dist = new Int8Array(size);
  dist.fill(-1);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0; queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const a = (s / n2) | 0, b = s % n2;
    const d = dist[s] + 1;
    const ba = a * stride, bb = b * stride;
    for (let k = 0; k < stride; k++) {
      const t = moveA[ba + k] * n2 + moveB[bb + k];
      if (dist[t] < 0) { dist[t] = d; queue[tail++] = t; }
    }
  }
  return dist;
}

let TABLES = null;
function buildTables() {
  if (TABLES) return TABLES;
  // transition tables
  const twistMove = new Int32Array(2187 * 18);
  for (let tw = 0; tw < 2187; tw++) {
    const co = decodeTwist(tw);
    for (let m = 0; m < 18; m++) {
      const c = newCube(); c.co = co.slice();
      applyMove(c, m);
      twistMove[tw * 18 + m] = twistIndex(c.co);
    }
  }
  const flipMove = new Int32Array(2048 * 18);
  for (let fl = 0; fl < 2048; fl++) {
    const eo = decodeFlip(fl);
    for (let m = 0; m < 18; m++) {
      const c = newCube(); c.eo = eo.slice();
      applyMove(c, m);
      flipMove[fl * 18 + m] = flipIndex(c.eo);
    }
  }
  const sliceMove = new Int32Array(495 * 18);
  for (let sl = 0; sl < 495; sl++) {
    const pos = decodeSlice(sl);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    // place slice edges (8..11) at pos, non-slice edges fill the rest in order
    const rest = [0, 1, 2, 3, 4, 5, 6, 7];
    const posSet = new Set(pos);
    let r = 0;
    for (let i = 0; i < 12; i++) {
      if (posSet.has(i)) ep[i] = 8 + pos.indexOf(i);
      else ep[i] = rest[r++];
    }
    for (let m = 0; m < 18; m++) {
      const c = newCube(); c.ep = ep.slice();
      applyMove(c, m);
      sliceMove[sl * 18 + m] = sliceIndex(c.ep);
    }
  }
  const cpMove2 = new Int32Array(40320 * 10);
  for (let idx = 0; idx < 40320; idx++) {
    const cp = decodePerm(idx, 8);
    for (let j = 0; j < 10; j++) {
      const c = newCube(); c.cp = cp.slice();
      applyMove(c, P2MOVES[j]);
      cpMove2[idx * 10 + j] = cornerPermIndex(c.cp);
    }
  }
  const e8Move2 = new Int32Array(40320 * 10);
  for (let idx = 0; idx < 40320; idx++) {
    const seq = decodePerm(idx, 8);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    let s = 0;
    for (let i = 0; i < 12; i++) if (ep[i] < 8) ep[i] = seq[s++];
    for (let j = 0; j < 10; j++) {
      const c = newCube(); c.ep = ep.slice();
      applyMove(c, P2MOVES[j]);
      e8Move2[idx * 10 + j] = edge8PermIndex(c.ep);
    }
  }
  const seMove2 = new Int32Array(24 * 10);
  for (let idx = 0; idx < 24; idx++) {
    const seq = decodePerm(idx, 4);
    const ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    let s = 0;
    for (let i = 0; i < 12; i++) if (ep[i] >= 8) ep[i] = 8 + seq[s++];
    for (let j = 0; j < 10; j++) {
      const c = newCube(); c.ep = ep.slice();
      applyMove(c, P2MOVES[j]);
      seMove2[idx * 10 + j] = sliceEdgePermIndex(c.ep);
    }
  }
  // pruning distances
  const twistDist = bfs(2187, { table: twistMove, stride: 18 }, new Int8Array(2187));
  const flipDist = bfs(2048, { table: flipMove, stride: 18 }, new Int8Array(2048));
  const sliceDist = bfs(495, { table: sliceMove, stride: 18 }, new Int8Array(495));
  const cpDist2 = bfs(40320, { table: cpMove2, stride: 10 }, new Int8Array(40320));
  const e8Dist2 = bfs(40320, { table: e8Move2, stride: 10 }, new Int8Array(40320));
  const seDist2 = bfs(24, { table: seMove2, stride: 10 }, new Int8Array(24));
  // combined (strong) tables: twist x slice, flip x slice (phase 1);
  // corner-perm x slice-edge, edge8-perm x slice-edge (phase 2)
  const twistSliceDist = bfsPair(2187, 495, twistMove, sliceMove, 18);
  const flipSliceDist = bfsPair(2048, 495, flipMove, sliceMove, 18);
  const cpSeDist2 = bfsPair(40320, 24, cpMove2, seMove2, 10);
  const e8SeDist2 = bfsPair(40320, 24, e8Move2, seMove2, 10);
  TABLES = { twistMove, flipMove, sliceMove, cpMove2, e8Move2, seMove2, twistDist, flipDist, sliceDist, cpDist2, e8Dist2, seDist2, twistSliceDist, flipSliceDist, cpSeDist2, e8SeDist2 };
  return TABLES;
}

// ---- whole-cube rotations (24) ----
// A rotation conjugates the cube: C' = R(C) is a different cube whose
// solutions map back via the inverse rotation. Each orientation gives the
// two-phase search a different phase-1 tree, i.e. independent lottery
// tickets for short solutions. Built from 3D facelet geometry, verified by
// the rotation tests (conjugate identity, round-trip, solve-and-map-back).
const FACE_NORM = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
const FACE_RIGHT = [[1, 0, 0], [0, 0, -1], [1, 0, 0], [1, 0, 0], [0, 0, 1], [-1, 0, 0]];
const FACE_UP = [[0, 0, -1], [0, 1, 0], [0, 1, 0], [0, 0, 1], [0, 1, 0], [0, 1, 0]];
const AXES = [[1, 0, 0], [-1, 0, 0], [0, 1, 0], [0, -1, 0], [0, 0, 1], [0, 0, -1]];
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const dot = (a, b) => a[0] * b[0] + a[1] * b[1] + a[2] * b[2];

let ROTATIONS = null;
function buildRotations() {
  if (ROTATIONS) return ROTATIONS;
  // facelet 3D centres + normals, and a lookup by (centre, normal)
  const centres = new Array(54), normals = new Array(54);
  const byKey = new Map();
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const i = f * 9 + r * 3 + c;
        const n = FACE_NORM[f], rt = FACE_RIGHT[f], up = FACE_UP[f];
        centres[i] = [n[0] + (c - 1) * rt[0] + (1 - r) * up[0], n[1] + (c - 1) * rt[1] + (1 - r) * up[1], n[2] + (c - 1) * rt[2] + (1 - r) * up[2]];
        normals[i] = n;
        byKey.set(centres[i].join(',') + '|' + n.join(','), i);
      }
    }
  }
  const rots = [];
  const byMat = new Map();
  for (const cx of AXES) {
    for (const cy of AXES) {
      if (dot(cx, cy) !== 0) continue;
      const cz = cross(cx, cy);
      const apply = (v) => [v[0] * cx[0] + v[1] * cy[0] + v[2] * cz[0], v[0] * cx[1] + v[1] * cy[1] + v[2] * cz[1], v[0] * cx[2] + v[1] * cy[2] + v[2] * cz[2]];
      const perm = new Array(54);
      for (let i = 0; i < 54; i++) {
        const j = byKey.get(apply(centres[i]).join(',') + '|' + apply(normals[i]).join(','));
        if (j === undefined) throw new Error('rotation: facelet image not found');
        perm[i] = j;
      }
      const faceMap = new Array(6);
      for (let f = 0; f < 6; f++) faceMap[f] = (perm[f * 9 + 4] / 9) | 0;
      const rot = { cx, cy, cz, perm, faceMap, name: 'URFDLB->' + faceMap.map((f) => FACES[f]).join(''), inv: -1 };
      byMat.set(cx.join(',') + ';' + cy.join(',') + ';' + cz.join(','), rots.length);
      rots.push(rot);
    }
  }
  // inverse rotation: transpose matrix (columns become rows)
  for (let k = 0; k < rots.length; k++) {
    const { cx, cy, cz } = rots[k];
    const ix = [cx[0], cy[0], cz[0]], iy = [cx[1], cy[1], cz[1]], iz = [cx[2], cy[2], cz[2]];
    const invKey = ix.join(',') + ';' + iy.join(',') + ';' + iz.join(',');
    rots[k].inv = byMat.get(invKey);
  }
  ROTATIONS = rots;
  return ROTATIONS;
}
function invertRotation(rot) { return ROTATIONS[rot.inv]; }
function rotateCube(c, rot) {
  const s = cubeToFacelets(c);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.perm[i]] = FACES[rot.faceMap[FACES.indexOf(s[i])]];
  return cubeFromFacelets(out.join(''));
}
function conjugateMove(m, rot) {
  return rot.faceMap[(m / 3) | 0] * 3 + (m % 3);
}
function conjugateMoves(moves, rot) {
  return moves.map((m) => conjugateMove(m, rot));
}

// ---- two-phase IDA* search ----
const ABORT = { tag: 'abort' };
const P2_ABORT = { tag: 'p2abort' };
const CANDDONE = { tag: 'canddone' };
const GOODENOUGH = { tag: 'goodenough' };

function h1Of(T, tw, fl, sl) {
  const a = T.twistSliceDist[tw * 495 + sl], b = T.flipSliceDist[fl * 495 + sl];
  return a > b ? a : b;
}
function h2Of(T, cpI, e8I, seI) {
  const a = T.cpSeDist2[cpI * 24 + seI], b = T.e8SeDist2[e8I * 24 + seI];
  return a > b ? a : b;
}

// Solve one cube (not its inverse). Returns move numbers or null.
// opts: nodeBudget, maxD1 (default 12), maxCand (phase-1 candidates per depth),
// p2NodeCap (nodes per phase-2 attempt), stopAt (stop once total <= stopAt).
function solveOnce(cube, T, opts) {
  const budget = opts.nodeBudget;
  const maxD1 = opts.maxD1 ?? 12;
  const maxCand = opts.maxCand ?? 60;
  const p2NodeCap = opts.p2NodeCap ?? 20000;
  const stopAt = opts.stopAt ?? 16;
  const nodes = { n: 0 };
  const stats = opts.stats ?? null;
  if (stats) { stats.nodes1 = 0; stats.nodes2 = 0; stats.bestD1 = -1; stats.bestD2 = -1; stats.candidates = 0; stats.visited = 0; stats.capHit = 0; }
  let best = null;
  let bestTotal = Infinity;

  // mutable search state (in-place, scratch arrays reused — no allocation per node)
  const st = cloneCube(cube);
  const path1 = new Array(24);
  const path2 = new Array(24);
  const sCp = new Array(8), sCo = new Array(8), sEp = new Array(12), sEo = new Array(12);
  const stack = [];
  // preallocated ordering buffers, indexed BY DEPTH (the search is recursive:
  // a shared buffer would be clobbered by the child call while the parent
  // still iterates it)
  const ordH1 = new Int32Array(32 * 18), ordM1 = new Int32Array(32 * 18);
  const ordH2 = new Int32Array(32 * 10), ordJ2 = new Int32Array(32 * 10);
  // Reset the search state to the input cube. Needed because CANDDONE /
  // GOODENOUGH unwind dfs1 without running the ancestors' unapplyM, leaving
  // the state mid-path; the next d1 iteration must start from the cube.
  const initCp = cube.cp.slice(), initCo = cube.co.slice(), initEp = cube.ep.slice(), initEo = cube.eo.slice();
  const initTw = twistIndex(cube.co), initFl = flipIndex(cube.eo), initSl = sliceIndex(cube.ep);
  function resetState() {
    st.cp = initCp.slice(); st.co = initCo.slice(); st.ep = initEp.slice(); st.eo = initEo.slice();
    tw = initTw; fl = initFl; sl = initSl; cpI = 0; e8I = 0; seI = 0;
    stack.length = 0;
  }
  let tw = initTw, fl = initFl, sl = initSl;
  let cpI = 0, e8I = 0, seI = 0;
  let solvedDepth = -1;

  function applyInPlace(m) {
    const M = MOVE18[m];
    for (let i = 0; i < 8; i++) { sCp[i] = st.cp[M.cp[i]]; sCo[i] = (st.co[M.cp[i]] + M.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { sEp[i] = st.ep[M.ep[i]]; sEo[i] = (st.eo[M.ep[i]] + M.eo[i]) % 2; }
    for (let i = 0; i < 8; i++) { st.cp[i] = sCp[i]; st.co[i] = sCo[i]; }
    for (let i = 0; i < 12; i++) { st.ep[i] = sEp[i]; st.eo[i] = sEo[i]; }
  }
  // Apply move m; inP2=true maintains the phase-2 coords via tables.
  // In phase 1 cpI/e8I/seI are stale and recomputed from the arrays when needed.
  function applyM(m, inP2, j) {
    stack.push(tw, fl, sl, cpI, e8I, seI);
    applyInPlace(m);
    tw = T.twistMove[tw * 18 + m];
    fl = T.flipMove[fl * 18 + m];
    sl = T.sliceMove[sl * 18 + m];
    if (inP2) {
      cpI = T.cpMove2[cpI * 10 + j];
      e8I = T.e8Move2[e8I * 10 + j];
      seI = T.seMove2[seI * 10 + j];
    }
  }
  function unapplyM(m) {
    applyInPlace(invMove(m));
    seI = stack.pop(); e8I = stack.pop(); cpI = stack.pop();
    sl = stack.pop(); fl = stack.pop(); tw = stack.pop();
  }

  function dfs2b(depth, maxD, lastFace, p2nodes) {
    if (stats) stats.nodes2++;
    if (++p2nodes.n > p2NodeCap) throw P2_ABORT;
    if (++nodes.n >= budget) throw ABORT;
    const h = h2Of(T, cpI, e8I, seI);
    if (depth + h > maxD) return false;
    if (h === 0) { solvedDepth = depth; return true; }
    let n2 = 0;
    const b2 = depth * 10;
    for (let j = 0; j < 10; j++) {
      const m = P2MOVES[j];
      if ((m / 3 | 0) === lastFace) continue;
      const ch = h2Of(T, T.cpMove2[cpI * 10 + j], T.e8Move2[e8I * 10 + j], T.seMove2[seI * 10 + j]);
      if (depth + 1 + ch > maxD) continue;
      let k = n2++;
      while (k > 0 && ordH2[b2 + k - 1] > ch) { ordH2[b2 + k] = ordH2[b2 + k - 1]; ordJ2[b2 + k] = ordJ2[b2 + k - 1]; k--; }
      ordH2[b2 + k] = ch; ordJ2[b2 + k] = j;
    }
    for (let ci = 0; ci < n2; ci++) {
      const j = ordJ2[b2 + ci];
      const m = P2MOVES[j];
      applyM(m, true, j);
      path2[depth] = m;
      if (dfs2b(depth + 1, maxD, (m / 3) | 0, p2nodes)) return true;
      unapplyM(m);
      if (nodes.n >= budget) throw ABORT;
    }
    return false;
  }

  function tryPhase2b(d1) {
    cpI = cornerPermIndex(st.cp);
    e8I = edge8PermIndex(st.ep);
    seI = sliceEdgePermIndex(st.ep);
    const h = h2Of(T, cpI, e8I, seI);
    const limit = bestTotal === Infinity ? 18 : bestTotal - d1 - 1;
    if (h > limit) return;
    // Snapshot: dfs2b may abort mid-recursion (P2_ABORT) leaving the cube
    // and the coord stack mid-move; restore no matter how it exits.
    const snapCp = st.cp.slice(), snapCo = st.co.slice(), snapEp = st.ep.slice(), snapEo = st.eo.slice();
    const snapTw = tw, snapFl = fl, snapSl = sl, snapCpI = cpI, snapE8I = e8I, snapSeI = seI;
    const snapStackLen = stack.length;
    try {
      // iterative deepening in phase 2: shortest p2 for this candidate first
      for (let d2 = h; d2 <= limit; d2++) {
        const p2nodes = { n: 0 };
        solvedDepth = -1;
        let ok = false;
        try {
          ok = dfs2b(0, d2, -1, p2nodes);
        } catch (e) {
          if (e !== P2_ABORT) throw e;
          break; // node cap hit on this candidate: give up on it
        }
        if (ok && solvedDepth >= 0) {
          const combined = simplifyMoves([...path1.slice(0, d1), ...path2.slice(0, solvedDepth)]);
          const total = combined.length;
          if (stats) stats.candidates++;
          if (globalThis.__V7_DEBUG) {
            const chk = cloneCube(cube);
            applyMoves(chk, combined);
            const raw = [...path1.slice(0, d1), ...path2.slice(0, solvedDepth)];
            const chkRaw = cloneCube(cube);
            applyMoves(chkRaw, raw);
            console.error('BOGUS? d1=', d1, 'd2=', solvedDepth, 'combinedSolved=', isSolved(chk), 'rawSolved=', isSolved(chkRaw));
            console.error('  combined=', combined.map(moveName).join(' '));
            console.error('  raw     =', raw.map(moveName).join(' '));
            console.error('  cube facelets now:', cubeToFacelets(cube));
            console.error('  st facelets now  :', cubeToFacelets(st));
          }
          if (total < bestTotal) {
            bestTotal = total;
            best = { moves: combined, total };
            if (stats) { stats.bestD1 = d1; stats.bestD2 = solvedDepth; }
          }
          break;
        }
      }
    } finally {
      st.cp = snapCp; st.co = snapCo; st.ep = snapEp; st.eo = snapEo;
      tw = snapTw; fl = snapFl; sl = snapSl; cpI = snapCpI; e8I = snapE8I; seI = snapSeI;
      stack.length = snapStackLen;
    }
  }

  let candCount = 0;
  function dfs1(depth, maxD, lastFace) {
    if (stats) stats.nodes1++;
    if (++nodes.n >= budget) throw ABORT;
    const h = h1Of(T, tw, fl, sl);
    if (depth + h > maxD) return;
    if (h === 0) {
      candCount++;
      if (stats) stats.visited++;
      tryPhase2b(depth);
      if (candCount >= maxCand) { if (stats) stats.capHit++; throw CANDDONE; }
      if (bestTotal <= stopAt) throw GOODENOUGH;
      return; // do not extend a subgroup state deeper at this maxD
    }
    let n1 = 0;
    const b1 = depth * 18;
    for (let m = 0; m < 18; m++) {
      if ((m / 3 | 0) === lastFace) continue;
      const ch = h1Of(T, T.twistMove[tw * 18 + m], T.flipMove[fl * 18 + m], T.sliceMove[sl * 18 + m]);
      if (depth + 1 + ch > maxD) continue;
      let k = n1++;
      while (k > 0 && ordH1[b1 + k - 1] > ch) { ordH1[b1 + k] = ordH1[b1 + k - 1]; ordM1[b1 + k] = ordM1[b1 + k - 1]; k--; }
      ordH1[b1 + k] = ch; ordM1[b1 + k] = m;
    }
    for (let ci = 0; ci < n1; ci++) {
      const m = ordM1[b1 + ci];
      applyM(m, false, 0);
      path1[depth] = m;
      dfs1(depth + 1, maxD, (m / 3) | 0);
      unapplyM(m);
      if (nodes.n >= budget) throw ABORT;
    }
  }

  const h0 = h1Of(T, tw, fl, sl);
  try {
    for (let d1 = h0; d1 <= maxD1; d1++) {
      if (bestTotal <= stopAt) break;
      if (d1 >= bestTotal) break; // phase 1 alone cannot beat best
      candCount = 0;
      resetState();
      try {
        dfs1(0, d1, -1);
      } catch (e) {
        if (e === ABORT) throw e;
        if (e === GOODENOUGH) break;
        if (e !== CANDDONE) throw e;
      }
    }
  } catch (e) {
    if (e !== ABORT) throw e;
  }
  return best ? best.moves : null;
}

function solveCube(cube, T, opts = {}) {
  const budget = opts.nodeBudget ?? 2_000_000;
  const half = Math.floor(budget / 2);
  const first = solveOnce(cube, T, { ...opts, nodeBudget: half });
  const firstTotal = first ? first.length : Infinity;
  const second = solveOnce(invertCube(cube), T, { ...opts, nodeBudget: budget - half, stopAt: Math.min(opts.stopAt ?? 16, firstTotal - 1) });
  if (!second) return first;
  const inv = invertMoves(second);
  if (!first || inv.length < first.length) return inv;
  return first;
}

// ---- driver: read /input, write /output ----
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const T = buildTables();
const ROTS = buildRotations();
function writeSol(id, moves) {
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
// Try one whole-cube rotation (r) of cube (or its inverse): solve the rotated
// cube, map the solution back. Returns the mapped moves or null.
function tryRot(cube, r, maxCand, stopAt) {
  const s2 = solveOnce(rotateCube(cube, ROTS[r]), T, { nodeBudget: 100_000_000, maxCand, stopAt });
  if (!s2) return null;
  return simplifyMoves(conjugateMoves(s2, invertRotation(ROTS[r])));
}
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = cubeFromFacelets(facelets);
  let best = null;
  if (cube) {
    // Phase A: cube + inverse, full candidate pool.
    // maxCand 10000 (not 20000): probe26 shows Phase A wall 22.8s vs 30.4s
    // and Phase B/C rotations recover most of the loss (i006/i009);
    // the 60s wall budget matters more than the last ~9 practice points.
    const sol = solveCube(cube, T, { nodeBudget: 100_000_000, maxCand: 10000 });
    if (sol) best = sol;
    // Phase B: rotation 2 (cheap pool) for cubes stuck at >= 19 moves.
    // Practice set: i005 direct -> 17, i010 inverse -> 17, i004 inverse -> 20.
    if (!best || best.length >= 19) {
      for (const inv of [false, true]) {
        const cand0 = tryRot(inv ? invertCube(cube) : cube, 2, 5000, best ? best.length - 1 : 22);
        if (!cand0) continue;
        const cand = inv ? simplifyMoves(invertMoves(cand0)) : cand0;
        if (!best || cand.length < best.length) best = cand;
      }
    }
    // Phase B2: rotation 8 (cheap pool, direct only) for cubes still stuck
    // at >= 20 moves. Practice set: i004 direct -> 20 (probe27, oracle-verified
    // at maxCand 5000 in 1.0s). Only >= 20 to save wall: cubes at 19 gain
    // nothing from rot 8 in the full 24-rotation sweeps (probe25).
    if (best && best.length >= 20) {
      const cand = tryRot(cube, 8, 5000, best.length - 1);
      if (cand && cand.length < best.length) best = cand;
    }
    // Phase C: rotation 12 (full pool) for cubes still at exactly 18 moves.
    // Practice set: i003 direct -> 16. Skip the inverse try once direct
    // already reached <= 16 (a further -1 is not worth a full pool scan).
    if (best && best.length === 18) {
      for (const inv of [false, true]) {
        if (inv && best.length <= 16) break;
        const cand0 = tryRot(inv ? invertCube(cube) : cube, 12, 20000, best.length - 1);
        if (!cand0) continue;
        const cand = inv ? simplifyMoves(invertMoves(cand0)) : cand0;
        if (cand.length < best.length) best = cand;
      }
    }
  }
  writeSol(id, best ?? []);
}
