// Rubik's Cube solver for make.fun rubiks-cube-solver-01.
//
// Kociemba's two-phase algorithm, written from the cube's geometry: the six
// face turns are derived from 3D sticker coordinates, the phase coordinates
// (twist, flip, slice, corner/edge permutations) get move tables, and BFS
// pruning tables guide an iterative-deepening search. Each cube is attacked
// from six views (itself, its inverse, and conjugates that put the RL and FB
// axes in the UD role) and the shortest solution wins. The search budgets
// nodes, never the clock, so two runs write identical bytes.
//
// Input:  /input/<id>/cube.txt   54-letter facelet string, faces U R F D L B
// Output: /output/<id>/solution.txt   moves in the half-turn metric
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
const SOLVED = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// ---------------------------------------------------------------- facelets
// Facelet numbering follows the kit's net: faces U, R, F, D, L, B, nine
// facelets each, row by row as seen from outside (U up for R, F, L, B).
const fIdx = (face, n) => 9 * FACES.indexOf(face) + n - 1;
// Corner positions URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; the three facelets
// of each, U/D facelet first.
const CORNER_FACELET = [
  [fIdx('U', 9), fIdx('R', 1), fIdx('F', 3)],
  [fIdx('U', 7), fIdx('F', 1), fIdx('L', 3)],
  [fIdx('U', 1), fIdx('L', 1), fIdx('B', 3)],
  [fIdx('U', 3), fIdx('B', 1), fIdx('R', 3)],
  [fIdx('D', 3), fIdx('F', 9), fIdx('R', 7)],
  [fIdx('D', 1), fIdx('L', 9), fIdx('F', 7)],
  [fIdx('D', 7), fIdx('B', 9), fIdx('L', 7)],
  [fIdx('D', 9), fIdx('R', 9), fIdx('B', 7)],
];
// Edge positions UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
const EDGE_FACELET = [
  [fIdx('U', 6), fIdx('R', 2)], [fIdx('U', 8), fIdx('F', 2)],
  [fIdx('U', 4), fIdx('L', 2)], [fIdx('U', 2), fIdx('B', 2)],
  [fIdx('D', 6), fIdx('R', 8)], [fIdx('D', 2), fIdx('F', 8)],
  [fIdx('D', 4), fIdx('L', 8)], [fIdx('D', 8), fIdx('B', 8)],
  [fIdx('F', 6), fIdx('R', 4)], [fIdx('F', 4), fIdx('L', 6)],
  [fIdx('B', 6), fIdx('L', 4)], [fIdx('B', 4), fIdx('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// 3D position of each cubie slot (x toward R, y toward U, z toward F).
const CORNER_POS = [
  [1, 1, 1], [-1, 1, 1], [-1, 1, -1], [1, 1, -1],
  [1, -1, 1], [-1, -1, 1], [-1, -1, -1], [1, -1, -1],
];
const EDGE_POS = [
  [1, 1, 0], [0, 1, 1], [-1, 1, 0], [0, 1, -1],
  [1, -1, 0], [0, -1, 1], [-1, -1, 0], [0, -1, -1],
  [1, 0, 1], [-1, 0, 1], [-1, 0, -1], [1, 0, -1],
];
const FACE_NORMAL = {
  U: [0, 1, 0], R: [1, 0, 0], F: [0, 0, 1],
  D: [0, -1, 0], L: [-1, 0, 0], B: [0, 0, -1],
};
// (position, normal) of every facelet, assembled from the tables above.
const GEO = new Array(54);
for (let i = 0; i < 6; i++) GEO[9 * i + 4] = { pos: FACE_NORMAL[FACES[i]], n: FACE_NORMAL[FACES[i]] };
CORNER_FACELET.forEach((fl, ci) => fl.forEach((fi) => { GEO[fi] = { pos: CORNER_POS[ci], n: FACE_NORMAL[FACES[(fi / 9) | 0]] }; }));
EDGE_FACELET.forEach((fl, ei) => fl.forEach((fi) => { GEO[fi] = { pos: EDGE_POS[ei], n: FACE_NORMAL[FACES[(fi / 9) | 0]] }; }));
const geoKey = (p, n) => p.join(',') + '|' + n.join(',');
const GEO_INDEX = new Map(GEO.map((g, i) => [geoKey(g.pos, g.n), i]));

// ---------------------------------------------------------------- cubies
// A cube is cp/co (8 corners) and ep/eo (12 edges): cp[i] is the cubie at
// slot i, co[i] its twist (0 = U/D sticker on a U/D face).
class Cube {
  constructor(o) {
    this.cp = o ? o.cp.slice() : [0, 1, 2, 3, 4, 5, 6, 7];
    this.co = o ? o.co.slice() : [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = o ? o.ep.slice() : [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11];
    this.eo = o ? o.eo.slice() : [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  clone() { return new Cube(this); }
  cornerMultiply(m) {
    const cp = new Array(8), co = new Array(8);
    for (let to = 0; to < 8; to++) {
      const from = m.cp[to];
      cp[to] = this.cp[from];
      co[to] = (this.co[from] + m.co[to]) % 3;
    }
    this.cp = cp; this.co = co;
    return this;
  }
  edgeMultiply(m) {
    const ep = new Array(12), eo = new Array(12);
    for (let to = 0; to < 12; to++) {
      const from = m.ep[to];
      ep[to] = this.ep[from];
      eo[to] = (this.eo[from] + m.eo[to]) % 2;
    }
    this.ep = ep; this.eo = eo;
    return this;
  }
  multiply(m) { return this.cornerMultiply(m).edgeMultiply(m); }
  turn(m) {
    const face = BASIC[(m / 3) | 0];
    for (let k = 0; k <= m % 3; k++) this.multiply(face);
    return this;
  }
  apply(moves) { for (const m of moves) this.turn(m); return this; }
  isSolved() {
    for (let i = 0; i < 8; i++) if (this.cp[i] !== i || this.co[i] !== 0) return false;
    for (let i = 0; i < 12; i++) if (this.ep[i] !== i || this.eo[i] !== 0) return false;
    return true;
  }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cube();
    const seenC = new Set();
    for (let i = 0; i < 8; i++) {
      let ori = 0;
      while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
      if (ori === 3) return null;
      const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
      const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
      const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
      if (j < 0 || seenC.has(j)) return null;
      seenC.add(j);
      c.cp[i] = j; c.co[i] = ori;
    }
    const seenE = new Set();
    for (let i = 0; i < 12; i++) {
      const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j);
      c.ep[i] = j; c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}

// The six quarter turns, derived from geometry: rotating one layer of
// stickers by 90 degrees about its face axis (clockwise seen from outside),
// then reading the result back as cubies.
const LAYER_ROT = {
  U: { axis: 1, layer: 1, rot: ([x, y, z]) => [-z, y, x] },
  D: { axis: 1, layer: -1, rot: ([x, y, z]) => [z, y, -x] },
  R: { axis: 0, layer: 1, rot: ([x, y, z]) => [x, z, -y] },
  L: { axis: 0, layer: -1, rot: ([x, y, z]) => [x, -z, y] },
  F: { axis: 2, layer: 1, rot: ([x, y, z]) => [y, -x, z] },
  B: { axis: 2, layer: -1, rot: ([x, y, z]) => [-y, x, z] },
};
function faceletTurn(face) {
  const { axis, layer, rot } = LAYER_ROT[face];
  const perm = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = GEO[i];
    perm[i] = g.pos[axis] === layer ? GEO_INDEX.get(geoKey(rot(g.pos), rot(g.n))) : i;
  }
  return perm;
}
const BASIC = FACES.split('').map((face) => {
  const perm = faceletTurn(face);
  const out = new Array(54);
  for (let i = 0; i < 54; i++) out[perm[i]] = SOLVED[i];
  const c = Cube.fromFacelets(out.join(''));
  if (c === null) throw new Error('derived turn ' + face + ' is not a cube');
  return Object.freeze({ cp: c.cp, co: c.co, ep: c.ep, eo: c.eo });
});

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
const Cnk = (n, k) => {
  if (k < 0 || n < k) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
};
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Lehmer-code rank of a permutation of 0..n-1 (given as values), and inverse.
function permRank(p) {
  let rank = 0;
  const n = p.length;
  for (let i = 0; i < n; i++) {
    let smaller = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) smaller++;
    rank += smaller * FACT[n - 1 - i];
  }
  return rank;
}
function permUnrank(rank, n) {
  const pool = Array.from({ length: n }, (_, i) => i);
  const out = new Array(n);
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const k = (rank / f) | 0;
    rank -= k * f;
    out[i] = pool.splice(k, 1)[0];
  }
  return out;
}

const twistGet = (c) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; };
function twistSet(c, v) {
  let parity = 0;
  for (let i = 6; i >= 0; i--) { const o = v % 3; v = (v / 3) | 0; c.co[i] = o; parity += o; }
  c.co[7] = (3 - (parity % 3)) % 3;
}
const flipGet = (c) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; };
function flipSet(c, v) {
  let parity = 0;
  for (let i = 10; i >= 0; i--) { const o = v % 2; v = (v / 2) | 0; c.eo[i] = o; parity += o; }
  c.eo[11] = (2 - (parity % 2)) % 2;
}
// Slice coordinate: which 4 of the 12 edge slots hold the slice cubies
// (FR, FL, BL, BR = cubies 8..11), 0 when they are home in slots 8..11.
// Combinadic rank of the slots, mirrored so home is 0.
function sliceGet(c) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) pos.push(i);
  return 494 - (Cnk(pos[0], 1) + Cnk(pos[1], 2) + Cnk(pos[2], 3) + Cnk(pos[3], 4));
}
function slicePositions(rank) {
  const pos = [0, 0, 0, 0];
  let r = 494 - rank;
  for (let k = 4; k >= 1; k--) {
    let p = k - 1;
    while (Cnk(p + 1, k) <= r) p++;
    pos[k - 1] = p;
    r -= Cnk(p, k);
  }
  return pos;
}
// FRtoBR: slice * 24 + permutation of the slice cubies in slot order.
function frtobrGet(c) {
  const sliceCubies = [];
  for (let i = 0; i < 12; i++) if (c.ep[i] >= 8) sliceCubies.push(c.ep[i] - 8);
  return sliceGet(c) * 24 + permRank(sliceCubies);
}
function frtobrSet(c, v) {
  const slice = (v / 24) | 0;
  const perm = permUnrank(v % 24, 4);
  const pos = slicePositions(slice);
  const rest = [];
  for (let i = 0; i < 12; i++) if (!pos.includes(i)) rest.push(i);
  pos.forEach((p, k) => { c.ep[p] = 8 + perm[k]; });
  rest.forEach((p, k) => { c.ep[p] = k; });
}
const cornerPermGet = (c) => permRank(c.cp);
function cornerPermSet(c, v) { c.cp = permUnrank(v, 8); }
// Permutation of the 8 UD edges within slots 0..7 (phase-2 states only).
const edgePermGet = (c) => permRank(c.ep.slice(0, 8));
function edgePermSet(c, v) {
  const p = permUnrank(v, 8);
  for (let i = 0; i < 8; i++) c.ep[i] = p[i];
  for (let i = 8; i < 12; i++) c.ep[i] = i;
}
const slicePermGet = (c) => permRank(c.ep.slice(8).map((e) => e - 8));
function slicePermSet(c, v) {
  const p = permUnrank(v, 4);
  for (let i = 0; i < 4; i++) c.ep[8 + i] = 8 + p[i];
}
function cornerParity(c) {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
}

const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_FRTOBR = 11880;
const N_CORNER = 40320, N_EDGE = 40320, N_SLICEPERM = 24;
// Phase 2 moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// Moves allowed after face `last` (6 = none): never the same face twice,
// opposite faces only in the order U D, R L, F B.
const NEXT1 = Array.from({ length: 7 }, (_, last) => {
  const out = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) out.push(face * 3 + p);
    }
  }
  return Int8Array.from(out);
});
const NEXT2 = Array.from({ length: 7 }, (_, last) =>
  Int8Array.from(MOVES2.filter((m) => last === 6 || (((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3))));

// ---------------------------------------------------------------- tables
const T = {};
function moveTable(get, set, size, corners) {
  const table = new Int32Array(size * 18);
  const cube = new Cube();
  const apply = corners ? 'cornerMultiply' : 'edgeMultiply';
  for (let i = 0; i < size; i++) {
    set(cube, i);
    for (let j = 0; j < 6; j++) {
      for (let k = 0; k < 3; k++) {
        cube[apply](BASIC[j]);
        table[i * 18 + j * 3 + k] = get(cube);
      }
      cube[apply](BASIC[j]);
    }
  }
  return table;
}
// Breadth-first distances over a coordinate product; `next(state, move)`.
function bfsTable(size, moves, next) {
  const dist = new Uint8Array(size).fill(255);
  const queue = new Int32Array(size);
  let head = 0, tail = 0;
  dist[0] = 0;
  queue[tail++] = 0;
  while (head < tail) {
    const s = queue[head++];
    const d = dist[s] + 1;
    for (let i = 0; i < moves.length; i++) {
      const t = next(s, moves[i]);
      if (dist[t] === 255) { dist[t] = d; queue[tail++] = t; }
    }
  }
  return dist;
}
const ALL18 = Array.from({ length: 18 }, (_, m) => m);
// A quarter turn flips corner parity; a half turn keeps it.
const parityAfter = (parity, m) => parity ^ (m % 3 === 1 ? 0 : 1);

function initTables() {
  if (T.ready) return;
  T.twistMove = moveTable(twistGet, twistSet, N_TWIST, true);
  T.flipMove = moveTable(flipGet, flipSet, N_FLIP, false);
  T.frtobrMove = moveTable(frtobrGet, frtobrSet, N_FRTOBR, false);
  T.cornerMove = moveTable(cornerPermGet, cornerPermSet, N_CORNER, true);
  T.edgeMove = moveTable(edgePermGet, edgePermSet, N_EDGE, false);
  T.slicePermMove = moveTable(slicePermGet, slicePermSet, N_SLICEPERM, false);
  const sliceAfter = (slice, m) => (T.frtobrMove[slice * 24 * 18 + m] / 24) | 0;
  T.sliceTwist = bfsTable(N_SLICE * N_TWIST, ALL18, (s, m) => {
    const slice = s % N_SLICE, twist = (s / N_SLICE) | 0;
    return T.twistMove[twist * 18 + m] * N_SLICE + sliceAfter(slice, m);
  });
  T.sliceFlip = bfsTable(N_SLICE * N_FLIP, ALL18, (s, m) => {
    const slice = s % N_SLICE, flip = (s / N_SLICE) | 0;
    return T.flipMove[flip * 18 + m] * N_SLICE + sliceAfter(slice, m);
  });
  T.twistFlip = bfsTable(N_TWIST * N_FLIP, ALL18, (s, m) => {
    const flip = s % N_FLIP, twist = (s / N_FLIP) | 0;
    return T.twistMove[twist * 18 + m] * N_FLIP + T.flipMove[flip * 18 + m];
  });
  T.cornerSlice = bfsTable(N_CORNER * N_SLICEPERM * 2, MOVES2, (s, m) => {
    const parity = s % 2, sp = ((s / 2) | 0) % N_SLICEPERM, cp = (s / (2 * N_SLICEPERM)) | 0;
    return (T.cornerMove[cp * 18 + m] * N_SLICEPERM + T.slicePermMove[sp * 18 + m]) * 2 + parityAfter(parity, m);
  });
  T.edgeSlice = bfsTable(N_EDGE * N_SLICEPERM * 2, MOVES2, (s, m) => {
    const parity = s % 2, sp = ((s / 2) | 0) % N_SLICEPERM, ep = (s / (2 * N_SLICEPERM)) | 0;
    return (T.edgeMove[ep * 18 + m] * N_SLICEPERM + T.slicePermMove[sp * 18 + m]) * 2 + parityAfter(parity, m);
  });
  T.ready = true;
}

// ---------------------------------------------------------------- search
const dist1 = (flip, twist, slice) => Math.max(
  T.sliceFlip[flip * N_SLICE + slice],
  T.sliceTwist[twist * N_SLICE + slice],
  T.twistFlip[twist * N_FLIP + flip],
);
const dist2 = (cp, ep, sp, par) => Math.max(
  T.cornerSlice[(cp * N_SLICEPERM + sp) * 2 + par],
  T.edgeSlice[(ep * N_SLICEPERM + sp) * 2 + par],
);

// Solves `cube` (one view of the real cube): phase-1 depth ascending, at
// each phase-1 leaf phase-2 depth ascending, keeping the shortest solution
// seen and tightening the bound as better ones land. With firstOnly it stops
// at the first solution (total at most 30); otherwise it keeps improving
// within maxLen until `budget` search nodes are spent. Returns {moves, nodes}.
function searchView(cube, budget, maxLen, firstOnly) {
  const flip0 = flipGet(cube);
  const twist0 = twistGet(cube);
  const slice0 = (frtobrGet(cube) / 24) | 0;
  const d1min = dist1(flip0, twist0, slice0);
  const path = new Int8Array(64);
  let spent = 0;
  let stop = false;
  let best = null;
  let bestLen = maxLen + 1;

  function phase2(depth, togo, cp, ep, sp, par, last) {
    if (++spent > budget) { stop = true; return false; }
    if (togo === 0) return dist2(cp, ep, sp, par) === 0;
    if (dist2(cp, ep, sp, par) > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        T.cornerMove[cp * 18 + m], T.edgeMove[ep * 18 + m],
        T.slicePermMove[sp * 18 + m], parityAfter(par, m), (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  // At a phase-1 leaf: replay the phase-1 moves on the cubies to read the
  // phase-2 coordinates, then search phase 2 for anything beating bestLen.
  function startPhase2(d1) {
    const c = cube.clone();
    for (let i = 0; i < d1; i++) c.turn(path[i]);
    const cp = cornerPermGet(c);
    const ep = edgePermGet(c);
    const sp = slicePermGet(c);
    const par = cornerParity(c);
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(cp, ep, sp, par);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, cp, ep, sp, par, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (firstOnly) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > budget) { stop = true; return; }
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0 && (depth === 0 || !IN_MOVES2[path[depth - 1]])) {
        startPhase2(depth);
      }
      return;
    }
    if (dist1(flip, twist, slice) > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        T.flipMove[flip * 18 + m], T.twistMove[twist * 18 + m],
        (T.frtobrMove[slice * 24 * 18 + m] / 24) | 0, (m / 3) | 0);
      if (stop) return;
    }
  }

  // Phase-1 depth runs past the subgroup distance: a longer phase 1 can
  // land on a subgroup state with a much shorter phase 2.
  for (let d1 = d1min; d1 <= 16 && d1 < bestLen && !stop; d1++) {
    phase1(0, d1, flip0, twist0, slice0, 6);
  }
  return { moves: best, nodes: Math.min(spent, budget) };
}

// ---------------------------------------------------------------- views
function inverseCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) { inv.cp[c.cp[i]] = i; inv.co[c.cp[i]] = (3 - c.co[i]) % 3; }
  for (let i = 0; i < 12; i++) { inv.ep[c.ep[i]] = i; inv.eo[c.ep[i]] = c.eo[i]; }
  return inv;
}
const invertMoves = (moves) => moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + [2, 1, 0][m % 3]);

// Whole-cube rotations putting another axis in the UD role, applied at the
// facelet level with colours relabelled so centres stay fixed (conjugation).
const ROT_X = ([x, y, z]) => [x, -z, y];
const ROT_Z = ([x, y, z]) => [-y, x, z];
function rotateCube(c, R) {
  const s = c.toFacelets();
  const out = new Array(54);
  for (let i = 0; i < 54; i++) {
    const g = GEO[i];
    out[GEO_INDEX.get(geoKey(R(g.pos), R(g.n)))] = s[i];
  }
  const map = {};
  for (let i = 0; i < 6; i++) map[out[9 * i + 4]] = FACES[i];
  return Cube.fromFacelets(out.map((ch) => map[ch]).join(''));
}
function faceMapOf(R) {
  const m = {};
  for (const fc of FACES) {
    const rn = R(FACE_NORMAL[fc]).join(',');
    for (const g of FACES) if (FACE_NORMAL[g].join(',') === rn) m[fc] = g;
  }
  return m;
}
function unmapMoves(moves, R) {
  const fwd = faceMapOf(R);
  const inv = {};
  for (const k in fwd) inv[fwd[k]] = k;
  return moves.map((m) => FACES.indexOf(inv[FACES[(m / 3) | 0]]) * 3 + (m % 3));
}

// The six views of a cube, each with the map taking its solution back to a
// solution of the original cube.
function viewsOf(cube) {
  const views = [
    { cube, back: (m) => m },
    { cube: inverseCube(cube), back: invertMoves },
  ];
  for (const R of [ROT_X, ROT_Z]) {
    const rc = rotateCube(cube, R);
    views.push({ cube: rc, back: (m) => unmapMoves(m, R) });
    views.push({ cube: inverseCube(rc), back: (m) => unmapMoves(invertMoves(m), R) });
  }
  return views;
}

// ---------------------------------------------------------------- simplify
// Merge same-face neighbours and commute opposite faces past each other
// when that exposes a merge. Opposite faces turn disjoint layers, so they
// commute; the caller verifies the result still solves the cube.
function simplify(moves) {
  let cur = moves.slice();
  let changed = true;
  while (changed) {
    changed = false;
    const merged = [];
    for (const m of cur) {
      const top = merged[merged.length - 1];
      if (top !== undefined && ((top / 3) | 0) === ((m / 3) | 0)) {
        const q = ((top % 3) + 1 + (m % 3) + 1) % 4;
        merged.pop();
        if (q !== 0) merged.push(((m / 3) | 0) * 3 + q - 1);
        changed = true;
      } else merged.push(m);
    }
    cur = merged;
    for (let i = 0; i + 1 < cur.length; i++) {
      const a = (cur[i] / 3) | 0, b = (cur[i + 1] / 3) | 0;
      if (Math.abs(a - b) === 3) {
        const swapped = cur.slice();
        swapped[i] = cur[i + 1]; swapped[i + 1] = cur[i];
        // Would the swap merge with a neighbour?
        const leftMerge = i > 0 && ((swapped[i - 1] / 3) | 0) === ((swapped[i] / 3) | 0);
        const rightMerge = i + 2 < swapped.length && ((swapped[i + 2] / 3) | 0) === ((swapped[i + 1] / 3) | 0);
        if (leftMerge || rightMerge) { cur = swapped; changed = true; }
      }
    }
  }
  return cur;
}

// ---------------------------------------------------------------- driver
const QUICK_NODES = 2000000;    // per view, first-solution pass
const IMPROVE_NODES = 6000000;  // per view, shortening pass

function solveCube(cube) {
  if (cube.isSolved()) return [];
  const views = viewsOf(cube);
  let best = null;
  // First-solution pass over every view: a guaranteed answer. Views are
  // ranked by what they found, so the shortening pass starts with the most
  // promising view and tightens the bound for the rest.
  const quickLen = new Map();
  for (const v of views) {
    const r = searchView(v.cube, QUICK_NODES, 30, true);
    if (r.moves) {
      const orig = v.back(r.moves);
      quickLen.set(v, orig.length);
      if (!best || orig.length < best.length) best = orig;
    } else quickLen.set(v, 99);
  }
  if (!best) {
    // No view answered inside the quick budget: spend much more on the
    // plain view before giving up on this cube.
    const r = searchView(cube, 40000000, 30, true);
    if (!r.moves) return null;
    best = r.moves;
  }
  views.sort((a, b) => quickLen.get(a) - quickLen.get(b));
  // Shortening pass: keep improving the best solution, per view, in budget.
  for (const v of views) {
    if (best.length <= 13) break;
    const r = searchView(v.cube, IMPROVE_NODES, best.length - 1, false);
    if (r.moves) {
      const orig = v.back(r.moves);
      if (orig.length < best.length) best = orig;
    }
  }
  const simple = simplify(best);
  if (cube.clone().apply(simple).isSolved()) return simple;
  return best;
}

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
for (const id of readdirSync(I).sort()) {
  let solution = [];
  try {
    const cube = Cube.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
    if (cube !== null) solution = solveCube(cube) ?? [];
  } catch {
    solution = [];
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), solution.map(moveName).join(' ') + '\n');
}
