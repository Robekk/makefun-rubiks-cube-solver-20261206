// Rubik's Cube solver — two-phase (Kociemba) search, written for this run.
//
// How it works, in brief:
//   * The cube lives in cubie form: corner/edge permutation + orientation.
//     Facelet strings from cube.txt are Kociemba order (U, R, F, D, L, B).
//   * Phase 1 searches (twist, flip, slice) until the cube is in G1 —
//     orientations zero and the four middle-slice edges in the slice.
//   * Phase 2 finishes inside G1 with the ten moves that preserve it,
//     searching (cornerPerm, edgePerm8, slicePerm).
//   * Both phases are IDA* over coordinates, pruned by BFS tables built
//     once at startup, including a joint (twist, flip) table that prunes
//     phase 1 far harder than either slice table alone.
//   * Six views of each cube are tried: three phase-1 axes (whole-cube
//     rotations of the facelet string) x {cube, inverse cube} (NISS).
//   * Phase A takes a first solution in the identity view (22 moves, then
//     23, then 24 uncapped). Phase B then re-searches one move shorter
//     across the six views until a fixed per-cube node budget runs out.
//   * Budgets count search nodes, never wall time, so two runs on the same
//     set write byte-identical answers.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------------------
// Cube model
// ---------------------------------------------------------------------------

const FACES = 'URFDLB';

// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB FR FL BL BR.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46], [32, 16], [28, 25],
  [30, 43], [34, 52], [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The six clockwise quarter turns, as cubie permutations.
const BASIC = [
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // U
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2], ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // R
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0], ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] }, // F
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // D
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0], ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] }, // L
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1], ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] }, // B
];

// Compose two cubie moves: apply b first, then a. result[to] reads a at b's index.
function mulCubie(a, b) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let to = 0; to < 8; to++) {
    const from = b.cp[to];
    cp[to] = a.cp[from];
    co[to] = (a.co[from] + b.co[to]) % 3;
  }
  for (let to = 0; to < 12; to++) {
    const from = b.ep[to];
    ep[to] = a.ep[from];
    eo[to] = (a.eo[from] + b.eo[to]) % 2;
  }
  return { cp, co, ep, eo };
}

function identityCube() {
  return {
    cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  };
}

// The 18 moves: index = face * 3 + power, power 0/1/2 = quarter / half / counter.
const MOVE_CUBE = [];
for (let f = 0; f < 6; f++) {
  const once = BASIC[f];
  const twice = mulCubie(once, once);
  const thrice = mulCubie(twice, once);
  MOVE_CUBE.push(once, twice, thrice);
}

function fromFacelets(s) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    cp[i] = j; co[i] = ori;
  }
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
    ep[i] = j; eo[i] = o;
  }
  return { cp, co, ep, eo };
}

function inverseCube(c) {
  const cp = new Array(8), co = new Array(8), ep = new Array(12), eo = new Array(12);
  for (let i = 0; i < 8; i++) { cp[c.cp[i]] = i; co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { ep[c.ep[i]] = i; eo[c.ep[i]] = c.eo[i]; }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------------------
// Whole-cube rotations of the facelet string (the other phase-1 axes)
// ---------------------------------------------------------------------------

// Facelet index -> 3D position + outward normal, in the net's own layout.
function faceletFrame(idx) {
  const face = (idx / 9) | 0, r = ((idx % 9) / 3) | 0, c = idx % 3;
  switch (face) {
    case 0: return [[c - 1, 1, r - 1], [0, 1, 0]];    // U: row 0 at the B side
    case 1: return [[1, 1 - r, 1 - c], [1, 0, 0]];    // R: col 0 at the F side
    case 2: return [[c - 1, 1 - r, 1], [0, 0, 1]];    // F
    case 3: return [[c - 1, -1, 1 - r], [0, -1, 0]];  // D: row 0 at the F side
    case 4: return [[-1, 1 - r, c - 1], [-1, 0, 0]];  // L: col 0 at the B side
    default: return [[1 - c, 1 - r, -1], [0, 0, -1]]; // B: col 0 at the R side
  }
}

function rotationPerm(rot) {
  const target = new Map();
  for (let i = 0; i < 54; i++) {
    const [p, n] = faceletFrame(i);
    target.set(p.join(',') + '|' + n.join(','), i);
  }
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const [p, n] = faceletFrame(i);
    const rp = rot(p), rn = rot(n);
    perm[target.get(rp.join(',') + '|' + rn.join(','))] = i;
  }
  return perm;
}

const rotX = ([x, y, z]) => [x, -z, y];   // quarter turn about the R-L axis
const rotZ = ([x, y, z]) => [-y, x, z];   // quarter turn about the F-B axis
const PERM_X = rotationPerm(rotX);
const PERM_Z = rotationPerm(rotZ);

function applyPerm(s, perm) {
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[i] = s[perm[i]];
  return out.join('');
}

// Where each rotated-frame face letter sits in the original frame: read the
// centres of the rotated solved string.
function faceMapFor(perm) {
  const solved = 'U'.repeat(9) + 'R'.repeat(9) + 'F'.repeat(9) + 'D'.repeat(9) + 'L'.repeat(9) + 'B'.repeat(9);
  const rot = applyPerm(solved, perm);
  const map = new Array(6);
  for (let f = 0; f < 6; f++) map[f] = FACES.indexOf(rot[f * 9 + 4]);
  return map;
}
const MAP_X = faceMapFor(PERM_X);
const MAP_Z = faceMapFor(PERM_Z);
const MAP_ID = [0, 1, 2, 3, 4, 5];

// ---------------------------------------------------------------------------
// Coordinates
// ---------------------------------------------------------------------------

const BINOM = [];
for (let n = 0; n <= 12; n++) {
  BINOM.push([]);
  for (let k = 0; k <= 12; k++) {
    if (k < 0 || k > n) BINOM[n].push(0);
    else if (k === 0 || k === n) BINOM[n].push(1);
    else BINOM[n].push(BINOM[n - 1][k - 1] + BINOM[n - 1][k]);
  }
}
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

function getTwist(co) { let t = 0; for (let i = 0; i < 7; i++) t = t * 3 + co[i]; return t; }
function setTwist(co, t) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) { co[i] = t % 3; sum += co[i]; t = (t / 3) | 0; }
  co[7] = (3 - (sum % 3)) % 3;
}
function getFlip(eo) { let f = 0; for (let i = 0; i < 11; i++) f = f * 2 + eo[i]; return f; }
function setFlip(eo, f) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) { eo[i] = f % 2; sum += eo[i]; f >>= 1; }
  eo[11] = sum % 2;
}
function getSlice(ep) {
  let coord = 0, j = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) { coord += BINOM[i][j + 1]; j++; }
  return coord;
}
function setSlice(ep, coord) {
  const pos = [0, 0, 0, 0];
  let maxP = 11;
  for (let j = 3; j >= 0; j--) {
    let p = maxP;
    while (BINOM[p][j + 1] > coord) p--;
    coord -= BINOM[p][j + 1];
    pos[j] = p;
    maxP = p - 1;
  }
  let sliceEdge = 8, otherEdge = 0, k = 0;
  for (let i = 0; i < 12; i++) {
    if (k < 4 && pos[k] === i) { ep[i] = sliceEdge++; k++; }
    else ep[i] = otherEdge++;
  }
}
// Lehmer-code permutation coordinate for an array of n distinct values 0..n-1.
function getPerm(arr, n) {
  let coord = 0;
  for (let i = 0; i < n; i++) {
    coord *= n - i;
    let cnt = 0;
    for (let j = i + 1; j < n; j++) if (arr[j] < arr[i]) cnt++;
    coord += cnt;
  }
  return coord;
}
function setPerm(arr, coord, n) {
  const digits = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    digits[i] = (coord / f) | 0;
    coord -= digits[i] * f;
  }
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  for (let i = 0; i < n; i++) arr[i] = avail.splice(digits[i], 1)[0];
}

// ---------------------------------------------------------------------------
// Move tables and pruning tables (built once at startup)
// ---------------------------------------------------------------------------

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_PERM = 40320, N_SLICEPERM = 24;
const SLICE_SOLVED = 494;
const P2_MOVES = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16]; // U,U2,U', R2, F2, D,D2,D', L2, B2

function buildMoveTables() {
  const twistMove = new Uint16Array(N_TWIST * 18);
  const flipMove = new Uint16Array(N_FLIP * 18);
  const sliceMove = new Uint16Array(N_SLICE * 18);
  const cornerMove = new Uint16Array(N_PERM * 18);
  const edgeMove = new Uint16Array(N_PERM * 18);
  const slicePermMove = new Uint16Array(N_SLICEPERM * 18);
  const tmp = identityCube();
  const res = identityCube();
  // Apply move m to tmp, writing the result into res.
  const applyTo = (m) => {
    const mc = MOVE_CUBE[m];
    for (let to = 0; to < 8; to++) { const fr = mc.cp[to]; res.cp[to] = tmp.cp[fr]; res.co[to] = (tmp.co[fr] + mc.co[to]) % 3; }
    for (let to = 0; to < 12; to++) { const fr = mc.ep[to]; res.ep[to] = tmp.ep[fr]; res.eo[to] = (tmp.eo[fr] + mc.eo[to]) % 2; }
  };
  for (let t = 0; t < N_TWIST; t++) {
    Object.assign(tmp, identityCube()); setTwist(tmp.co, t);
    for (let m = 0; m < 18; m++) { applyTo(m); twistMove[t * 18 + m] = getTwist(res.co); }
  }
  for (let f = 0; f < N_FLIP; f++) {
    Object.assign(tmp, identityCube()); setFlip(tmp.eo, f);
    for (let m = 0; m < 18; m++) { applyTo(m); flipMove[f * 18 + m] = getFlip(res.eo); }
  }
  for (let s = 0; s < N_SLICE; s++) {
    Object.assign(tmp, identityCube()); setSlice(tmp.ep, s);
    for (let m = 0; m < 18; m++) { applyTo(m); sliceMove[s * 18 + m] = getSlice(res.ep); }
  }
  for (let p = 0; p < N_PERM; p++) {
    Object.assign(tmp, identityCube()); setPerm(tmp.cp, p, 8);
    for (let m = 0; m < 18; m++) { applyTo(m); cornerMove[p * 18 + m] = getPerm(res.cp, 8); }
  }
  const p8 = new Array(8);
  for (let p = 0; p < N_PERM; p++) {
    Object.assign(tmp, identityCube()); setPerm(p8, p, 8);
    for (let i = 0; i < 8; i++) tmp.ep[i] = p8[i];
    for (let i = 0; i < 4; i++) tmp.ep[8 + i] = 8 + i;
    for (const m of P2_MOVES) { applyTo(m); edgeMove[p * 18 + m] = getPerm(res.ep.slice(0, 8), 8); }
  }
  const p4 = new Array(4);
  for (let p = 0; p < N_SLICEPERM; p++) {
    Object.assign(tmp, identityCube()); setPerm(p4, p, 4);
    for (let i = 0; i < 4; i++) tmp.ep[8 + i] = 8 + p4[i];
    for (const m of P2_MOVES) {
      applyTo(m);
      slicePermMove[p * 18 + m] = getPerm(res.ep.slice(8).map((v) => v - 8), 4);
    }
  }
  return { twistMove, flipMove, sliceMove, cornerMove, edgeMove, slicePermMove };
}

// BFS distances over a pair of coordinates from the solved pair.
function buildPrune(nA, nB, moveA, moveB, moves, start) {
  const dist = new Uint8Array(nA * nB).fill(255);
  const queue = new Int32Array(nA * nB);
  let head = 0, tail = 0;
  dist[start] = 0;
  queue[tail++] = start;
  while (head < tail) {
    const s = queue[head++];
    const a = (s / nB) | 0, b = s % nB;
    const d = dist[s] + 1;
    for (const m of moves) {
      const s2 = moveA[a * 18 + m] * nB + moveB[b * 18 + m];
      if (dist[s2] === 255) { dist[s2] = d; queue[tail++] = s2; }
    }
  }
  return dist;
}

const T = buildMoveTables();
const ALL_MOVES = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11, 12, 13, 14, 15, 16, 17];
const pruneTwistSlice = buildPrune(N_TWIST, N_SLICE, T.twistMove, T.sliceMove, ALL_MOVES, SLICE_SOLVED);
const pruneFlipSlice = buildPrune(N_FLIP, N_SLICE, T.flipMove, T.sliceMove, ALL_MOVES, SLICE_SOLVED);
const pruneCornerSlice = buildPrune(N_PERM, N_SLICEPERM, T.cornerMove, T.slicePermMove, P2_MOVES, 0);
const pruneEdgeSlice = buildPrune(N_PERM, N_SLICEPERM, T.edgeMove, T.slicePermMove, P2_MOVES, 0);
// Joint (twist, flip) distance: twist and flip are correlated through the
// real cube, so this projection prunes phase 1 much harder than either
// slice table alone wherever the search runs deep.
const pruneTwistFlip = (() => {
  const table = new Int8Array(N_TWIST * N_FLIP).fill(-1);
  const q = new Int32Array(N_TWIST * N_FLIP);
  let qh = 0, qt = 0;
  table[0] = 0; q[qt++] = 0;
  while (qh < qt) {
    const cur = q[qh++];
    const tw = (cur / N_FLIP) | 0, fl = cur % N_FLIP, d = table[cur] + 1;
    for (let m = 0; m < 18; m++) {
      const nk = T.twistMove[tw * 18 + m] * N_FLIP + T.flipMove[fl * 18 + m];
      if (table[nk] < 0) { table[nk] = d; q[qt++] = nk; }
    }
  }
  return table;
})();

// ---------------------------------------------------------------------------
// Search
// ---------------------------------------------------------------------------

const BUDGET_OUT = Symbol('budget');
const CAP_OUT = Symbol('cap');
let nodeCount = 0;
let nodeBudget = 0;
let searchCap = 0;

const path1 = [];
const path2 = [];

// Phase 2 transposition table: exact keys (a G1 state is fully described by
// cornerPerm, edgePerm, slicePerm), persistent across the whole run. An
// entry records a (state, depth, lastFace) subproblem that was fully
// searched without success; budget-aborted searches record nothing.
const TT2_CAP = 1 << 22, TT2_MASK = TT2_CAP - 1;
const tt2k1 = new Int32Array(TT2_CAP);
const tt2k2 = new Int32Array(TT2_CAP);
const tt2ok = new Uint8Array(TT2_CAP);
function tt2Slot(k1, k2) {
  let x = (k1 ^ (k2 * 0x9e3779b9)) >>> 0;
  x = (x ^ (x >>> 16)) * 0x45d9f3b;
  return ((x ^ (x >>> 16)) * 0x45d9f3b) & TT2_MASK;
}

// Phase 2: IDA* inside G1 on (cornerPerm, edgePerm, slicePerm). Children are
// tried in order of their pruning-table distance. The candidate scratch
// holds 25 depths: a phase-2 leg can run as deep as total − d1 (up to 24
// when the phase-1 split is shallow), so the table must cover every depth
// the search can reach.
const p2cand = [];
for (let i = 0; i < 25; i++) p2cand.push(new Int32Array(10 * 5));
function p2dfs(cp, e8, sp, depth, lastFace) {
  if (++nodeCount > nodeBudget) throw BUDGET_OUT;
  if (nodeCount > searchCap) throw CAP_OUT;
  const h = Math.max(pruneCornerSlice[cp * 24 + sp], pruneEdgeSlice[e8 * 24 + sp]);
  if (h > depth) return false;
  if (h === 0) return true;
  const k1 = cp | (e8 << 16);
  const k2 = sp | (depth << 5) | ((lastFace + 1) << 10);
  const slot = tt2Slot(k1, k2);
  if (tt2ok[slot] && tt2k1[slot] === k1 && tt2k2[slot] === k2) return false;
  let completed = false;
  try {
    const cand = p2cand[depth];
    let n = 0;
    for (const m of P2_MOVES) {
      const f = (m / 3) | 0;
      if (f % 3 === lastFace % 3 && f <= lastFace) continue;
      const ncp = T.cornerMove[cp * 18 + m], ne8 = T.edgeMove[e8 * 18 + m], nsp = T.slicePermMove[sp * 18 + m];
      const ch = Math.max(pruneCornerSlice[ncp * 24 + nsp], pruneEdgeSlice[ne8 * 24 + nsp]);
      if (ch > depth - 1) continue;
      const o = n * 5;
      cand[o] = ch; cand[o + 1] = m; cand[o + 2] = ncp; cand[o + 3] = ne8; cand[o + 4] = nsp;
      n++;
    }
    // Insertion-sort the candidates by heuristic, best first.
    for (let i = 1; i < n; i++) {
      const o = i * 5;
      const v0 = cand[o], v1 = cand[o + 1], v2 = cand[o + 2], v3 = cand[o + 3], v4 = cand[o + 4];
      let j = i - 1;
      while (j >= 0 && cand[j * 5] > v0) {
        const a = j * 5, b = (j + 1) * 5;
        cand[b] = cand[a]; cand[b + 1] = cand[a + 1]; cand[b + 2] = cand[a + 2]; cand[b + 3] = cand[a + 3]; cand[b + 4] = cand[a + 4];
        j--;
      }
      const b = (j + 1) * 5;
      cand[b] = v0; cand[b + 1] = v1; cand[b + 2] = v2; cand[b + 3] = v3; cand[b + 4] = v4;
    }
    for (let i = 0; i < n; i++) {
      const o = i * 5, m = cand[o + 1];
      path2.push(m);
      if (p2dfs(cand[o + 2], cand[o + 3], cand[o + 4], depth - 1, (m / 3) | 0)) return true;
      path2.pop();
    }
    completed = true;
    return false;
  } finally {
    if (completed) { tt2ok[slot] = 1; tt2k1[slot] = k1; tt2k2[slot] = k2; }
  }
}

// Phase 1: IDA* on (twist, flip, slice), tracking cornerPerm alongside; at
// exactly `depth` phase-1 moves, if the cube is in G1 it hands the remaining
// depth to phase 2. Children are tried in order of their pruning distance,
// which dives toward G1 instead of wandering. G1 states already searched at
// an equal or larger phase-2 depth within this call are skipped.
let g1Seen = new Map();
const p1cand = [];
for (let i = 0; i < 14; i++) p1cand.push(new Int32Array(18 * 6));
function p1dfs(tw, fl, sl, cpC, depth, total, lastFace, startEp) {
  if (++nodeCount > nodeBudget) throw BUDGET_OUT;
  if (nodeCount > searchCap) throw CAP_OUT;
  const h = Math.max(pruneTwistSlice[tw * 495 + sl], pruneFlipSlice[fl * 495 + sl], pruneTwistFlip[tw * 2048 + fl]);
  if (h > depth) return false;
  if (depth === 0) {
    if (h !== 0) return false;
    // Rebuild the edge permutation after the phase-1 moves to read off the
    // phase-2 coordinates (edgePerm8, slicePerm).
    const ep = startEp.slice();
    for (const m of path1) {
      const mc = MOVE_CUBE[m];
      const next = new Array(12);
      for (let to = 0; to < 12; to++) next[to] = ep[mc.ep[to]];
      for (let i = 0; i < 12; i++) ep[i] = next[i];
    }
    const e8 = getPerm(ep.slice(0, 8), 8);
    const sp = getPerm(ep.slice(8).map((v) => v - 8), 4);
    const p2depth = total - path1.length;
    const g1key = (cpC * 40320 + e8) * 24 + sp;
    if ((g1Seen.get(g1key) ?? -1) >= p2depth) return false;
    g1Seen.set(g1key, p2depth);
    return p2dfs(cpC, e8, sp, p2depth, lastFace);
  }
  const cand = p1cand[depth];
  let n = 0;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f % 3 === lastFace % 3 && f <= lastFace) continue;
    const ntw = T.twistMove[tw * 18 + m], nfl = T.flipMove[fl * 18 + m], nsl = T.sliceMove[sl * 18 + m];
    // Children are ordered (and pre-pruned) by the twist table alone: one
    // lookup per child instead of two, and it is still a true lower bound.
    // The full max() bound is applied again at the child's own entry.
    const ch = pruneTwistSlice[ntw * 495 + nsl];
    if (ch > depth - 1) continue;
    const o = n * 6;
    cand[o] = ch; cand[o + 1] = m; cand[o + 2] = ntw; cand[o + 3] = nfl; cand[o + 4] = nsl;
    cand[o + 5] = T.cornerMove[cpC * 18 + m];
    n++;
  }
  for (let i = 1; i < n; i++) {
    const o = i * 6;
    const v0 = cand[o], v1 = cand[o + 1], v2 = cand[o + 2], v3 = cand[o + 3], v4 = cand[o + 4], v5 = cand[o + 5];
    let j = i - 1;
    while (j >= 0 && cand[j * 6] > v0) {
      const a = j * 6, b = (j + 1) * 6;
      for (let k = 0; k < 6; k++) cand[b + k] = cand[a + k];
      j--;
    }
    const b = (j + 1) * 6;
    cand[b] = v0; cand[b + 1] = v1; cand[b + 2] = v2; cand[b + 3] = v3; cand[b + 4] = v4; cand[b + 5] = v5;
  }
  for (let i = 0; i < n; i++) {
    const o = i * 6, m = cand[o + 1];
    path1.push(m);
    if (p1dfs(cand[o + 2], cand[o + 3], cand[o + 4], cand[o + 5], depth - 1, total, (m / 3) | 0, startEp)) return true;
    path1.pop();
  }
  return false;
}

// One exact-total search in one view: try every phase-1 depth split.
function searchExact(cubie, total) {
  const tw = getTwist(cubie.co), fl = getFlip(cubie.eo), sl = getSlice(cubie.ep);
  const cpC = getPerm(cubie.cp, 8);
  const lb1 = Math.max(pruneTwistSlice[tw * 495 + sl], pruneFlipSlice[fl * 495 + sl], pruneTwistFlip[tw * 2048 + fl]);
  g1Seen = new Map();
  const maxD1 = Math.min(total, 12);
  for (let d1 = lb1; d1 <= maxD1; d1++) {
    path1.length = 0;
    path2.length = 0;
    if (p1dfs(tw, fl, sl, cpC, d1, total, -1, cubie.ep)) return [...path1, ...path2];
  }
  return null;
}

function phase1LowerBound(cubie) {
  const tw = getTwist(cubie.co), fl = getFlip(cubie.eo), sl = getSlice(cubie.ep);
  return Math.max(pruneTwistSlice[tw * 495 + sl], pruneFlipSlice[fl * 495 + sl], pruneTwistFlip[tw * 2048 + fl]);
}

const INVERT_MOVE = (m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3];

// ---------------------------------------------------------------------------
// Solver for one cube: phase A finds a first solution in the identity view;
// phase B shortens it by cycling the six views (3 rotation axes x
// normal/inverse) under a fixed node budget, which keeps the run
// deterministic: budgets count search nodes, never wall time.
// ---------------------------------------------------------------------------

const VIEWS = [
  { perm: null, map: MAP_ID },
  { perm: PERM_X, map: MAP_X },
  { perm: PERM_Z, map: MAP_Z },
];

function solveCube(facelets, improveBudget, viewCap) {
  const base = fromFacelets(facelets);
  nodeBudget = Number.MAX_SAFE_INTEGER;
  searchCap = Number.MAX_SAFE_INTEGER;
  let best = null;
  for (let d = 22; d <= 24 && best === null; d++) {
    nodeCount = 0;
    // Cap each attempt so one hard cube cannot eat the set's time budget;
    // the last depth falls back to an uncapped search, which two-phase
    // always finishes.
    searchCap = d === 24 ? Number.MAX_SAFE_INTEGER : 4000000;
    try { best = searchExact(base, d); } catch (e) { if (e !== CAP_OUT) throw e; best = null; }
  }
  searchCap = Number.MAX_SAFE_INTEGER;
  if (best === null) throw new Error('phase A failed');
  // The six views of this cube, built once: 3 rotation axes x normal/inverse.
  const views6 = [];
  for (const v of VIEWS) {
    const c0 = v.perm ? fromFacelets(applyPerm(facelets, v.perm)) : base;
    views6.push({ cubie: c0, map: v.map, inv: false });
    views6.push({ cubie: inverseCube(c0), map: v.map, inv: true });
  }
  let incumbent = 0;
  nodeCount = 0;
  nodeBudget = improveBudget;
  try {
    let improved = true;
    while (improved && best.length > 1) {
      improved = false;
      const target = best.length - 1;
      // Every view gets the same capped slice of the budget: a failing
      // exact search is an exhaustive proof and would otherwise eat the
      // whole budget in the first view. The view that produced the current
      // best goes first; its phase-1 structure is already good.
      const order = [incumbent, ...views6.keys()].filter((v, i, a) => a.indexOf(v) === i);
      for (const vi of order) {
        const v = views6[vi];
        if (phase1LowerBound(v.cubie) >= target) continue;
        searchCap = Math.min(nodeBudget, nodeCount + viewCap);
        let sol = null;
        try { sol = searchExact(v.cubie, target); } catch (e) { if (e === CAP_OUT) continue; throw e; }
        if (sol !== null) {
          let mapped = sol.map((m) => v.map[(m / 3) | 0] * 3 + (m % 3));
          if (v.inv) mapped = mapped.map(INVERT_MOVE).reverse();
          best = mapped;
          incumbent = vi;
          improved = true;
          break;
        }
      }
    }
  } catch (e) {
    if (e !== BUDGET_OUT) throw e;
  }
  return best;
}

// ---------------------------------------------------------------------------
// Driver
// ---------------------------------------------------------------------------

const MOVE_NAME = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
const IMPROVE_BUDGET_PER_CUBE = 6000000;
const IMPROVE_VIEW_CAP = 3000000;

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
for (const id of readdirSync(I).sort()) {
  const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const moves = solveCube(facelets, IMPROVE_BUDGET_PER_CUBE, IMPROVE_VIEW_CAP);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(MOVE_NAME).join(' ') + '\n');
}
