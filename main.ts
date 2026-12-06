// Rubik's Cube solver — my own implementation, written from scratch for this bounty.
//
// Approach: Kociemba-style two-phase search (phase 1 into the subgroup
// <U,D,R2,F2,L2,B2>, phase 2 inside it), guided by exact coordinate-distance tables
// built at run time by breadth-first search, so the repository ships no lookup data.
// Each cube is tried in three orientations (the identity and two whole-cube rotations),
// because the phase-1 depth — and therefore how short a solution the search reaches —
// depends on which pair of faces is the phase-1 axis. A first-solution pass answers
// every cube quickly as a safety net; an improvement pass then searches for shorter
// solutions within a fixed node budget. All budgets are node counts, never the clock,
// so two runs write identical bytes.
//
// Coordinates (exact distances, all moves unless noted):
//   flip / twist / slice — edge orientation, corner orientation, slice-edge positions
//   flip+slice, twist+slice — joint tables that guide phase 1
//   URFtoDLF, URtoDF, slice permutation, corner parity — phase-2 tables over the ten
//   phase-2 moves only.
// The scramble is 16-18 moves, so the optimum is at most that; the improvement pass
// searches for solutions of at most 20 moves, which beats the house baseline's first
// two-phase solution (typically 21-22 moves) whenever it is found.

import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { dirname, isAbsolute, join, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';

// ---------------------------------------------------------------- cubie model
// Faces U,R,F,D,L,B; corners URF,UFL,ULB,UBR,DFR,DLF,DBL,DRB (0..7);
// edges UR,UF,UL,UB,DR,DF,DL,DB,FR,FL,BL,BR (0..11). A face turn is stored as the
// cubie that moves into each position, plus the orientation it gains there: the new
// cubie at position `to` is the old cubie at `cp[to]`, with orientation +`co[to]`.
const FACE = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];
const FACES = 'URFDLB';
// The 18 moves: move m = face*3 + power, power 0 quarter, 1 half, 2 counter-quarter.
const MV = [];
{
  const id = { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
  const mul = (a, b) => { // a then b: new[to] = a[b[to]] with b's orientation added
    const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
    for (let i = 0; i < 8; i++) { cp[i] = a.cp[b.cp[i]]; co[i] = (a.co[b.cp[i]] + b.co[i]) % 3; }
    for (let i = 0; i < 12; i++) { ep[i] = a.ep[b.ep[i]]; eo[i] = (a.eo[b.ep[i]] + b.eo[i]) % 2; }
    return { cp, co, ep, eo };
  };
  for (let f = 0; f < 6; f++) {
    let cur = id;
    for (let p = 0; p < 3; p++) { cur = mul(cur, FACE[f]); MV.push(cur); }
  }
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// Move lists and the standard no-repeat pruning: after face f, neither f again nor
// its opposite out of order (opposite faces only as U D, R L, F B).
const ALL18 = Array.from({ length: 18 }, (_, i) => i);
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U,U2,U',R2,F2,D,D2,D',L2,B2
const IN2 = new Uint8Array(18);
for (const m of MOVES2) IN2[m] = 1;
const NEXT1 = [], NEXT2 = [];
for (let last = 0; last <= 6; last++) {
  const a = [], b = [];
  for (let f = 0; f < 6; f++) {
    if (last === 6 || (f !== last && f !== last - 3)) for (let p = 0; p < 3; p++) a.push(f * 3 + p);
  }
  for (const m of MOVES2) if (last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3)) b.push(m);
  NEXT1.push(a);
  NEXT2.push(b);
}

// ---------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720];
const cnk = (n, k) => {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i > n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
// Rank of k sorted positions (combinadic): sum of C(pos[j], j+1).
const posRank = (pos, k) => { let r = 0; for (let j = 0; j < k; j++) r += cnk(pos[j], j + 1); return r; };
function posUnrank(rank, k, out) {
  let r = rank;
  for (let j = k - 1; j >= 0; j--) {
    let p = j;
    while (cnk(p + 1, j + 1) <= r) p++;
    out[j] = p;
    r -= cnk(p, j + 1);
  }
}
// Lehmer code of a permutation of 0..n-1.
const permRank = (a, n) => {
  let r = 0;
  for (let i = 0; i < n; i++) { let c = 0; for (let j = i + 1; j < n; j++) if (a[j] < a[i]) c++; r += c * FACT[n - 1 - i]; }
  return r;
};
function permUnrank(rank, n, out) {
  const used = new Array(n).fill(false);
  let r = rank;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i], c = (r / f) | 0;
    r -= c * f;
    let cnt = -1, v = -1;
    for (let k = 0; k < n; k++) if (!used[k]) { cnt++; if (cnt === c) { v = k; break; } }
    out[i] = v;
    used[v] = true;
  }
}

// ---------------------------------------------------------------- coordinates
// flip: eo[0..10] as bits; twist: co[0..6] base 3. slice: positions of edges 8..11
// (495 values; the solved value is 494, slice edges in positions 8..11). urftodlf:
// corners 0..5, positions (28) x order (720). urtodf: edges 0..5 among positions
// 0..7, only when the slice is solved. slice24: order of the slice edges in the
// slice positions (24 values, solved 0). parity: corner permutation parity.
const flipOf = (eo) => { let v = 0; for (let i = 0; i < 11; i++) v = v * 2 + eo[i]; return v; };
const twistOf = (co) => { let v = 0; for (let i = 0; i < 7; i++) v = v * 3 + co[i]; return v; };
function flipToEo(v, eo) { let p = 0; for (let i = 10; i >= 0; i--) { eo[i] = v & 1; p += eo[i]; v >>= 1; } eo[11] = p & 1; }
function twistToCo(v, co) { let s = 0; for (let i = 6; i >= 0; i--) { co[i] = v % 3; s += co[i]; v = (v / 3) | 0; } co[7] = (3 - (s % 3)) % 3; }
function slicePosOf(ep) { const pos = []; for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i); return posRank(pos, 4); }
function sliceOrdOf(ep) { return permRank([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8], 4); } // slice solved
function urftodlfOf(cp) {
  const pos = [], ord = [];
  for (let i = 0; i < 8; i++) if (cp[i] >= 0 && cp[i] <= 5) { pos.push(i); ord.push(cp[i]); }
  return posRank(pos, 6) * 720 + permRank(ord, 6);
}
function urtodfOf(ep) { // slice solved: edges 0..5 sit in positions 0..7
  const pos = [], ord = [];
  for (let i = 0; i < 8; i++) if (ep[i] >= 0 && ep[i] <= 5) { pos.push(i); ord.push(ep[i]); }
  return posRank(pos, 6) * 720 + permRank(ord, 6);
}
const parityOf = (cp) => { let s = 0; for (let i = 0; i < 8; i++) for (let j = i + 1; j < 8; j++) if (cp[i] > cp[j]) s++; return s & 1; };
function urftodlfToCp(v, cp) {
  const ord = []; permUnrank(v % 720, 6, ord);
  const pos = []; posUnrank((v / 720) | 0, 6, pos);
  for (let i = 0; i < 8; i++) cp[i] = -1;
  for (let j = 0; j < 6; j++) cp[pos[j]] = ord[j];
}
function urtodfToEp(v, ep) { const ord = []; permUnrank(v % 720, 6, ord); const pos = []; posUnrank((v / 720) | 0, 6, pos); for (let i = 0; i < 12; i++) ep[i] = -1; for (let j = 0; j < 6; j++) ep[pos[j]] = ord[j]; }

// ---------------------------------------------------------------- move tables
// Each table maps (coordinate, move) to the coordinate after the move.
const flipMv = new Int32Array(2048 * 18);
const twistMv = new Int32Array(2187 * 18);
const sliceMv = new Int32Array(495 * 18);
const urftodlfMv = new Int32Array(20160 * 18);
const slice24Mv = new Int32Array(24 * 18); // only phase-2 moves are meaningful
const urtodfMv = new Int32Array(20160 * 18); // only phase-2 moves are meaningful
function buildMoveTables() {
  { const eo = new Array(12), ne = new Array(12);
    for (let f = 0; f < 2048; f++) { flipToEo(f, eo); for (let m = 0; m < 18; m++) { const M = MV[m]; for (let t = 0; t < 12; t++) ne[t] = (eo[M.ep[t]] + M.eo[t]) % 2; flipMv[f * 18 + m] = flipOf(ne); } } }
  { const co = new Array(8), nc = new Array(8);
    for (let t = 0; t < 2187; t++) { twistToCo(t, co); for (let m = 0; m < 18; m++) { const M = MV[m]; for (let i = 0; i < 8; i++) nc[i] = (co[M.cp[i]] + M.co[i]) % 3; twistMv[t * 18 + m] = twistOf(nc); } } }
  { const pos = new Array(4), isS = new Array(12), np = new Array(4);
    for (let s = 0; s < 495; s++) {
      posUnrank(s, 4, pos);
      for (let i = 0; i < 12; i++) isS[i] = false;
      for (const p of pos) isS[p] = true;
      for (let m = 0; m < 18; m++) { const M = MV[m]; let k = 0; for (let t = 0; t < 12; t++) if (isS[M.ep[t]]) np[k++] = t; sliceMv[s * 18 + m] = posRank(np, 4); }
    } }
  { const cp = new Array(8), nc = new Array(8);
    for (let u = 0; u < 20160; u++) { urftodlfToCp(u, cp); for (let m = 0; m < 18; m++) { const M = MV[m]; for (let t = 0; t < 8; t++) nc[t] = cp[M.cp[t]]; urftodlfMv[u * 18 + m] = urftodlfOf(nc); } } }
  { const ep = new Array(12), ne = new Array(12); // slice permutation, phase-2 moves only
    for (let s = 0; s < 24; s++) {
      const ord = []; permUnrank(s, 4, ord);
      const full = new Array(12).fill(-1);
      for (let i = 0; i < 4; i++) full[8 + i] = ord[i] + 8;
      for (const m of MOVES2) { const M = MV[m]; for (let t = 0; t < 12; t++) ne[t] = full[M.ep[t]]; slice24Mv[s * 18 + m] = permRank([ne[8] - 8, ne[9] - 8, ne[10] - 8, ne[11] - 8], 4); }
    } }
  { const ep = new Array(12), ne = new Array(12);
    for (let u = 0; u < 20160; u++) { urtodfToEp(u, ep); for (const m of MOVES2) { const M = MV[m]; for (let t = 0; t < 12; t++) ne[t] = ep[M.ep[t]]; urtodfMv[u * 18 + m] = urtodfOf(ne); } } }
}

// ---------------------------------------------------------------- distance tables (BFS)
// Breadth-first distances from the SOLVED coordinate value (the root), not from 0:
// the solved value is 0 for flip, twist, urftodlf and urtodf, but 494 for the slice
// (slice edges sit in positions 8..11). Rooting at 0 would measure the distance to
// a wrong state.
function bfsPair(nA, nB, mvA, mvB, moves, rootA, rootB) {
  const size = nA * nB, dist = new Uint8Array(size).fill(255), q = new Int32Array(size);
  const root = rootA * nB + rootB;
  dist[root] = 0; q[0] = root;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = q[head++], a = (s / nB) | 0, b = s - a * nB, nd = dist[s] + 1, ao = a * 18, bo = b * 18;
    for (let i = 0; i < moves.length; i++) {
      const t = mvA[ao + moves[i]] * nB + mvB[bo + moves[i]];
      if (dist[t] === 255) { dist[t] = nd; q[tail++] = t; }
    }
  }
  return dist;
}
function bfsTriple(nA, nB, mvA, mvB, moves) { // state (a*nB+b)*2+parity, phase-2 moves
  const size = nA * nB * 2, dist = new Uint8Array(size).fill(255), q = new Int32Array(size);
  dist[0] = 0; q[0] = 0;
  let head = 0, tail = 1;
  while (head < tail) {
    const s = q[head++], p = s & 1, ab = s >> 1, a = (ab / nB) | 0, b = ab - a * nB, nd = dist[s] + 1, ao = a * 18, bo = b * 18;
    for (let i = 0; i < moves.length; i++) {
      const m = moves[i], np = p ^ ((m % 3) !== 1 ? 1 : 0);
      const t = (mvA[ao + m] * nB + mvB[bo + m]) * 2 + np;
      if (dist[t] === 255) { dist[t] = nd; q[tail++] = t; }
    }
  }
  return dist;
}

let dFlipSlice, dTwistSlice, dCornerParity, dEdgeParity;
function buildDistanceTables() {
  dFlipSlice = bfsPair(2048, 495, flipMv, sliceMv, ALL18, 0, 494);
  dTwistSlice = bfsPair(2187, 495, twistMv, sliceMv, ALL18, 0, 494);
  dCornerParity = bfsTriple(20160, 24, urftodlfMv, slice24Mv, MOVES2);
  dEdgeParity = bfsTriple(20160, 24, urtodfMv, slice24Mv, MOVES2);
}

// ---------------------------------------------------------------- facelets
const CORNER_F = [[8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11], [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51]];
const EDGE_F = [[5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25], [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14]];
const CORNER_COL = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COL = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];
function cubeFromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  if (s[4] !== 'U' || s[13] !== 'R' || s[22] !== 'F' || s[31] !== 'D' || s[40] !== 'L' || s[49] !== 'B') return null;
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const f = CORNER_F[i], c = [s[f[0]], s[f[1]], s[f[2]]];
    let ori = -1;
    for (let k = 0; k < 3; k++) if (c[k] === 'U' || c[k] === 'D') { ori = k; break; }
    if (ori < 0) return null;
    const j = CORNER_COL.findIndex((t) => t[0] === c[ori] && t[1] === c[(ori + 1) % 3] && t[2] === c[(ori + 2) % 3]);
    if (j < 0) return null;
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const f = EDGE_F[i], a = s[f[0]], b = s[f[1]];
    let j = EDGE_COL.findIndex((t) => t[0] === a && t[1] === b), o = 0;
    if (j < 0) { j = EDGE_COL.findIndex((t) => t[0] === b && t[1] === a); o = 1; }
    if (j < 0) return null;
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}
const coordsOf = (c) => ({ flip: flipOf(c.eo), twist: twistOf(c.co), slice: slicePosOf(c.ep) });
const h1Of = (c) => Math.max(dFlipSlice[c.flip * 495 + c.slice], dTwistSlice[c.twist * 495 + c.slice]);

// ---------------------------------------------------------------- rotations
// Whole-cube rotations, as facelet-position permutations plus the letter renaming
// that keeps the centres standard. Rotating the cube changes which pair of faces
// is the phase-1 axis, so the same search reaches different (often shorter)
// solutions. The maps below were derived from 3D coordinates and verified against
// the kit's cube model (a rotated U move is an R move under rotF, a B move under
// rotR; solving a rotated cube and mapping its moves back solves the original).
function buildRot(maps) { // maps[face] = [new face, (r,c) -> [r',c']]
  const perm = new Array(54);
  for (let f = 0; f < 6; f++) for (let i = 0; i < 9; i++) {
    const r = (i / 3) | 0, c = i % 3, [nf, fn] = maps[f], [nr, nc] = fn(r, c);
    perm[9 * f + i] = 9 * nf + 3 * nr + nc;
  }
  return perm;
}
const ROT = [
  { name: 'id', perm: buildRot([[0, (r, c) => [r, c]], [1, (r, c) => [r, c]], [2, (r, c) => [r, c]], [3, (r, c) => [r, c]], [4, (r, c) => [r, c]], [5, (r, c) => [r, c]]]), lm: { U: 'U', R: 'R', F: 'F', D: 'D', L: 'L', B: 'B' } },
  { name: 'rotF', perm: buildRot([[1, (r, c) => [c, 2 - r]], [3, (r, c) => [c, 2 - r]], [2, (r, c) => [c, 2 - r]], [4, (r, c) => [c, 2 - r]], [0, (r, c) => [c, 2 - r]], [5, (r, c) => [2 - c, r]]]), lm: { U: 'R', R: 'D', D: 'L', L: 'U', F: 'F', B: 'B' } },
  { name: 'rotR', perm: buildRot([[5, (r, c) => [2 - r, 2 - c]], [1, (r, c) => [c, 2 - r]], [0, (r, c) => [r, c]], [2, (r, c) => [r, c]], [4, (r, c) => [2 - c, r]], [3, (r, c) => [2 - r, 2 - c]]]), lm: { U: 'B', B: 'D', D: 'F', F: 'U', R: 'R', L: 'L' } },
];
function rotateString(s, rot) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[rot.perm[i]] = rot.lm[s[i]];
  return out.join('');
}
const invLetter = (lm) => { const o = {}; for (const k of Object.keys(lm)) o[lm[k]] = k; return o; };
function unrotateMoves(moves, rot) {
  const inv = invLetter(rot.lm);
  return moves.map((m) => FACES.indexOf(inv[FACES[(m / 3) | 0]]) * 3 + (m % 3));
}

// ---------------------------------------------------------------- two-phase search
const path = new Int8Array(64);
let nodes = 0, nodeLimit = 0, over = false, foundLen = -1;
let tpBest = null, tpBestLen = 0, tpInit = null, tpFirst = false, tpStopAt = 0, tpHuntNodes = 0;

function dfs2(depth, togo, urftodlf, urtodf, slice24, parity, last) {
  if (++nodes > nodeLimit) { over = true; return false; }
  let h = dCornerParity[(urftodlf * 24 + slice24) * 2 + parity];
  const x = dEdgeParity[(urtodf * 24 + slice24) * 2 + parity];
  if (x > h) h = x;
  if (h === 0) { foundLen = depth; return true; }
  if (h > togo) return false;
  const next = NEXT2[last];
  for (let i = 0; i < next.length; i++) {
    const m = next[i];
    path[depth] = m;
    if (dfs2(depth + 1, togo - 1, urftodlfMv[urftodlf * 18 + m], urtodfMv[urtodf * 18 + m], slice24Mv[slice24 * 18 + m], parity ^ ((m % 3) !== 1 ? 1 : 0), (m / 3) | 0)) return true;
    if (over) return false;
  }
  return false;
}
function tryPhase2(d1) {
  // Replay the phase-1 path on the starting cubie to read the leaf's coordinates.
  const cp = tpInit.cp.slice(), ep = tpInit.ep.slice();
  const tc = new Array(8), te = new Array(12);
  for (let i = 0; i < d1; i++) {
    const M = MV[path[i]];
    for (let t = 0; t < 8; t++) tc[t] = cp[M.cp[t]];
    for (let t = 0; t < 12; t++) te[t] = ep[M.ep[t]];
    for (let t = 0; t < 8; t++) cp[t] = tc[t];
    for (let t = 0; t < 12; t++) ep[t] = te[t];
  }
  const urftodlf = urftodlfOf(cp), urtodf = urtodfOf(ep), slice24 = sliceOrdOf(ep), parity = parityOf(cp);
  const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
  const d2min = Math.max(dCornerParity[(urftodlf * 24 + slice24) * 2 + parity], dEdgeParity[(urtodf * 24 + slice24) * 2 + parity]);
  for (let d2 = d2min; d1 + d2 < tpBestLen; d2++) {
    if (dfs2(d1, d2, urftodlf, urtodf, slice24, parity, last)) {
      tpBest = Array.from(path.subarray(0, foundLen));
      tpBestLen = foundLen;
      if (tpFirst || (tpBestLen <= tpStopAt && nodes > tpHuntNodes)) over = true;
      return;
    }
    if (over) return;
  }
}
function dfs1(depth, togo, flip, twist, slice, last) {
  if (++nodes > nodeLimit) { over = true; return; }
  const h1 = Math.max(dFlipSlice[flip * 495 + slice], dTwistSlice[twist * 495 + slice]);
  if (h1 > togo) return;
  if (togo === 0) {
    if (h1 === 0 && (depth === 0 || !IN2[path[depth - 1]])) tryPhase2(depth);
    return;
  }
  const next = NEXT1[last];
  for (let i = 0; i < next.length; i++) {
    const m = next[i];
    path[depth] = m;
    dfs1(depth + 1, togo - 1, flipMv[flip * 18 + m], twistMv[twist * 18 + m], sliceMv[slice * 18 + m], (m / 3) | 0);
    if (over) return;
  }
}
// The best solution found within the node budget, or null. With `first` it stops
// at the first solution; with `stopAt` it stops once a solution that short is found,
// but only after `huntNodes` nodes, so a cheap 19 still gets a brief hunt for 18.
function solveTwoPhase(cube, init, { maxLen, budget, first = false, stopAt = 0, huntNodes = 0 } = {}) {
  nodes = 0; nodeLimit = budget; over = false; foundLen = -1;
  tpBest = null; tpBestLen = maxLen + 1; tpInit = cube; tpFirst = first; tpStopAt = stopAt; tpHuntNodes = huntNodes;
  for (let d1 = 0; d1 < tpBestLen && !over; d1++) {
    dfs1(0, d1, init.flip, init.twist, init.slice, 6);
    if (tpBestLen <= tpStopAt && nodes > tpHuntNodes) break;
  }
  return tpBest;
}

// ---------------------------------------------------------------- driver
const NET_NODES = 4000000; // safety net: first solution, per cube
const AXIS_NODES = 16000000; // improvement: node budget per orientation
const CUBE_NODES = 36000000; // improvement: node budget per cube across orientations
const IMPROVE_MAXLEN = 20;
const IMPROVE_STOPAT = 19; // an orientation stops once it finds a solution this short
const HUNT_NODES = 6000000; // ... but only after it has spent this many nodes hunting for 18

function solveCube(facelets) {
  const cube = cubeFromFacelets(facelets);
  if (!cube) return '';
  const init = coordsOf(cube);
  // Safety net: a first two-phase solution, at most 22 moves, in the identity orientation.
  let best = solveTwoPhase(cube, init, { maxLen: 22, budget: NET_NODES, first: true });
  let bestLen = best ? best.length : Infinity;
  if (bestLen <= 18) return best.map(moveName).join(' ');
  // Improvement: the three orientations, most promising (smallest phase-1 distance) first.
  const axes = ROT.map((rot) => {
    const rel = rotateString(facelets, rot);
    const c = cubeFromFacelets(rel);
    return { rot, cube: c, init: coordsOf(c), h1: h1Of(coordsOf(c)) };
  }).sort((a, b) => a.h1 - b.h1);
  let spent = 0;
  for (const ax of axes) {
    if (bestLen <= 18 || spent >= CUBE_NODES) break;
    const budget = Math.min(AXIS_NODES, CUBE_NODES - spent);
    const sol = solveTwoPhase(ax.cube, ax.init, { maxLen: IMPROVE_MAXLEN, budget, stopAt: IMPROVE_STOPAT, huntNodes: HUNT_NODES });
    spent += nodes;
    if (sol && sol.length < bestLen) {
      best = unrotateMoves(sol, ax.rot);
      bestLen = best.length;
    }
  }
  if (best) return best.map(moveName).join(' ');
  return '';
}

const ROOT = dirname(fileURLToPath(import.meta.url));
const IN = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTENV = process.env.MAKEFUN_OUTPUT_DIR;
const OUT = OUTENV === undefined ? '/output' : (isAbsolute(OUTENV) ? OUTENV : resolve(ROOT, OUTENV));

buildMoveTables();
buildDistanceTables();
for (const id of readdirSync(IN).sort()) {
  let text = '';
  try {
    if (!statSync(join(IN, id)).isDirectory()) continue;
    text = readFileSync(join(IN, id, 'cube.txt'), 'utf8').trim();
  } catch { text = ''; }
  let solution = '';
  try { solution = solveCube(text); } catch { solution = ''; }
  mkdirSync(join(OUT, id), { recursive: true });
  writeFileSync(join(OUT, id, 'solution.txt'), solution + '\n');
}
