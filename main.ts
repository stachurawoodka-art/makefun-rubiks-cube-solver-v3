// Rubik's Cube solver: Herbert Kociemba's two-phase algorithm, implemented from scratch.
//
// A scrambled cube is reduced to the subgroup H = <U, D, R2, F2, L2, B2> (phase 1: fix all
// orientations and bring the four slice edges home), then solved inside H (phase 2). The search
// is iterative-deepening over the phase-1 depth with a fixed node budget, so it is fully
// deterministic: two runs on the same set write byte-identical outputs. It counts search nodes,
// never the wall clock.
//
// Coordinates (all built at run time, deterministically, by BFS over move tables):
//   phase 1: corner twist (2187), edge flip (2048), slice (495: which positions hold FR,FL,BL,BR)
//   phase 2: corner permutation URF..DLF (20160), edge permutation UR..DF (20160),
//            slice-edge order (24), corner parity (2)
// Pruning: phase 1 uses max(slice+flip, slice+twist, twist+flip) distances; phase 2 uses the
// two slice+permutation+parity tables. Move tables are built from the cubie model below.
//
// The algorithm is Kociemba's (published 1992); the facelet layout, move definitions and the
// coordinate idea follow the public two-phase description. No code is copied from any solver.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- the cubie model
const FACES = 'URFDLB';
// Corners URF, UFL, ULB, UBR, DFR, DLF, DBL, DRB; edges UR, UF, UL, UB, DR, DF, DL, DB, FR, FL, BL, BR.
const URF = 0, UFL = 1, ULB = 2, UBR = 3, DFR = 4, DLF = 5, DBL = 6, DRB = 7;
const UR = 0, UF = 1, UL = 2, UB = 3, DR = 4, DF = 5, DL = 6, DB = 7, FR = 8, FL = 9, BL = 10, BR = 11;
// The six face turns as cubie permutations and orientation changes (Kociemba's move table).
const BASIC = [
  { cp: [UBR, URF, UFL, ULB, DFR, DLF, DBL, DRB], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UB, UR, UF, UL, DR, DF, DL, DB, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [DFR, UFL, ULB, URF, DRB, DLF, DBL, UBR], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [FR, UF, UL, UB, BR, DF, DL, DB, DR, FL, BL, UR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [UFL, DLF, ULB, UBR, URF, DFR, DBL, DRB], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [UR, FL, UL, UB, DR, FR, DL, DB, UF, DF, BL, BR], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  { cp: [URF, UFL, ULB, UBR, DLF, DBL, DRB, DFR], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [UR, UF, UL, UB, DF, DL, DB, DR, FR, FL, BL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, ULB, DBL, UBR, DFR, UFL, DLF, DRB], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [UR, UF, BL, UB, DR, DF, FL, DB, FR, UL, DL, BR], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  { cp: [URF, UFL, UBR, DRB, DFR, DLF, ULB, DBL], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [UR, UF, UL, BR, DR, DF, DL, BL, FR, FL, UB, DB], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];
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

/** A cube in cubie form. Used only to parse facelets and to build the move tables. */
class Cubie {
  constructor() {
    this.cp = [0, 1, 2, 3, 4, 5, 6, 7]; this.co = [0, 0, 0, 0, 0, 0, 0, 0];
    this.ep = [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11]; this.eo = [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0];
  }
  cornerMul(m) {
    const cp = new Array(8), co = new Array(8);
    for (let t = 0; t < 8; t++) { const s = m.cp[t]; cp[t] = this.cp[s]; co[t] = (this.co[s] + m.co[t]) % 3; }
    this.cp = cp; this.co = co;
  }
  edgeMul(m) {
    const ep = new Array(12), eo = new Array(12);
    for (let t = 0; t < 12; t++) { const s = m.ep[t]; ep[t] = this.ep[s]; eo[t] = (this.eo[s] + m.eo[t]) % 2; }
    this.ep = ep; this.eo = eo;
  }
  basic(face) { this.cornerMul(BASIC[face]); this.edgeMul(BASIC[face]); }
  toFacelets() {
    const out = new Array(54);
    for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
    for (let i = 0; i < 8; i++) for (let n = 0; n < 3; n++)
      out[CORNER_FACELET[i][(n + this.co[i]) % 3]] = CORNER_COLOR[this.cp[i]][n];
    for (let i = 0; i < 12; i++) for (let n = 0; n < 2; n++)
      out[EDGE_FACELET[i][(n + this.eo[i]) % 2]] = EDGE_COLOR[this.ep[i]][n];
    return out.join('');
  }
  static fromFacelets(s) {
    if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
    for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
    const c = new Cubie();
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
      const a = s[EDGE_FACELET[i][0]], b = s[EDGE_FACELET[i][1]];
      let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
      let o = 0;
      if (j < 0) { j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a); o = 1; }
      if (j < 0 || seenE.has(j)) return null;
      seenE.add(j); c.ep[i] = j; c.eo[i] = o;
    }
    if (c.toFacelets() !== s) return null;
    return c;
  }
}
const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
function Cnk(n, k) {
  if (n < k || k < 0) return 0;
  if (k > n / 2) k = n - k;
  let s = 1;
  for (let i = n, j = 1; i !== n - k; i--, j++) { s *= i; s /= j; }
  return s;
}
// A permutation coordinate tracks a subset S of pieces (|S| = k) among n positions.
// index = comb * k! + lehmer, where comb ranks the set of positions holding S (combinadic)
// and lehmer ranks the order of S's pieces in position order (factorial number system).
function permGet(perm, pieces) {
  const n = perm.length, k = pieces.length;
  const inS = new Uint8Array(16);
  for (const p of pieces) inS[p] = 1;
  let comb = 0, x = 0;
  const seq = new Array(k);
  for (let pos = 0; pos < n; pos++) {
    const pc = perm[pos];
    if (pc >= 0 && inS[pc]) { comb += Cnk(pos, x + 1); seq[x] = pc; x++; }
  }
  let leh = 0;
  const rem = pieces.slice();
  for (let j = 0; j < k; j++) {
    const idx = rem.indexOf(seq[j]);
    leh = leh * (k - j) + idx;
    rem.splice(idx, 1);
  }
  return comb * FACT[k] + leh;
}
function permSet(perm, pieces, index) {
  const n = perm.length, k = pieces.length;
  const leh = index % FACT[k];
  let rem = (index / FACT[k]) | 0;
  const pos = new Array(k);
  for (let j = k - 1; j >= 0; j--) {
    let p = j;
    while (Cnk(p + 1, j + 1) <= rem) p++;
    pos[j] = p;
    rem -= Cnk(p, j + 1);
  }
  const remPieces = pieces.slice();
  const seq = new Array(k);
  let l = leh;
  for (let j = 0; j < k; j++) {
    const f = FACT[k - 1 - j];
    const idx = (l / f) | 0;
    l %= f;
    seq[j] = remPieces[idx];
    remPieces.splice(idx, 1);
  }
  for (let i = 0; i < n; i++) perm[i] = -1;
  for (let j = 0; j < k; j++) perm[pos[j]] = seq[j];
}
// Corner twist (base 3 of co[0..6]) and edge flip (base 2 of eo[0..10]).
const twistGet = (c) => { let v = 0; for (let i = 0; i < 7; i++) v = 3 * v + c.co[i]; return v; };
const twistSet = (c, t) => {
  let p = 0;
  for (let i = 6; i >= 0; i--) { const o = t % 3; t = (t / 3) | 0; c.co[i] = o; p += o; }
  c.co[7] = (3 - (p % 3)) % 3;
};
const flipGet = (c) => { let v = 0; for (let i = 0; i < 11; i++) v = 2 * v + c.eo[i]; return v; };
const flipSet = (c, f) => {
  let p = 0;
  for (let i = 10; i >= 0; i--) { const o = f % 2; f = (f / 2) | 0; c.eo[i] = o; p += o; }
  c.eo[11] = (2 - (p % 2)) % 2;
};
const cornerParity = (c) => {
  let s = 0;
  for (let i = 7; i >= 1; i--) for (let j = i - 1; j >= 0; j--) if (c.cp[j] > c.cp[i]) s++;
  return s % 2;
};
// Coordinate sizes. Slice = positions of the slice edges FR,FL,BL,BR (pieces 8..11);
// slice 494 (positions 8,9,10,11) is the subgroup's, so FRtoBR 494*24 = 11856 is home.
const N_TWIST = 2187, N_FLIP = 2048, N_SLICE = 495, N_FRTOBR = 11880;
const N_URFTODLF = 20160, N_URTODF = 20160, N_URTOUL = 1320, N_UBTODF = 1320;
const SLICE_HOME = 494, FRTOBR_HOME = SLICE_HOME * 24;
const CORNERS_URFTODLF = [0, 1, 2, 3, 4, 5];
const EDGES_URTODF = [0, 1, 2, 3, 4, 5];
const EDGES_URTOUL = [0, 1, 2];
const EDGES_UBTODF = [3, 4, 5];
const EDGES_FRTOBR = [8, 9, 10, 11];
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];
// Phase 2's moves: U, U2, U', R2, F2, D, D2, D', L2, B2.
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// Moves allowed after a move of face `last` (6 = start): never the same face twice running,
// and opposite faces only in the order U D, R L, F B (each unordered pair once).
const NEXT1 = [];
const NEXT2 = [];
for (let last = 0; last < 7; last++) {
  const a1 = [], a2 = [];
  for (let face = 0; face < 6; face++) {
    if (last === 6 || (face !== last && face !== last - 3)) {
      for (let p = 0; p < 3; p++) a1.push(face * 3 + p);
      // Phase 2: U and D take all three powers, R/F/L/B only the half turn.
      if (face === 0 || face === 3) { a2.push(face * 3, face * 3 + 1, face * 3 + 2); }
      else a2.push(face * 3 + 1);
    }
  }
  NEXT1.push(Int8Array.from(a1));
  NEXT2.push(Int8Array.from(a2));
}

// ---------------------------------------------------------------- tables
const T = {};
function buildMoveTable(size, setFn, getFn, isCorner) {
  const tab = new Int32Array(size * 18);
  const cube = new Cubie();
  for (let i = 0; i < size; i++) {
    setFn(cube, i);
    for (let face = 0; face < 6; face++) {
      for (let k = 0; k < 3; k++) {
        if (isCorner) cube.cornerMul(BASIC[face]); else cube.edgeMul(BASIC[face]);
        tab[i * 18 + face * 3 + k] = getFn(cube);
      }
      if (isCorner) cube.cornerMul(BASIC[face]); else cube.edgeMul(BASIC[face]);
    }
  }
  return tab;
}
function initTables() {
  if (T.ready) return;
  T.twist = buildMoveTable(N_TWIST, (c, i) => twistSet(c, i), twistGet, true);
  T.flip = buildMoveTable(N_FLIP, (c, i) => flipSet(c, i), flipGet, false);
  T.frtobr = buildMoveTable(N_FRTOBR, (c, i) => permSet(c.ep, EDGES_FRTOBR, i), (c) => permGet(c.ep, EDGES_FRTOBR), false);
  T.urftodlf = buildMoveTable(N_URFTODLF, (c, i) => permSet(c.cp, CORNERS_URFTODLF, i), (c) => permGet(c.cp, CORNERS_URFTODLF), true);
  T.urtodf = buildMoveTable(N_URTODF, (c, i) => permSet(c.ep, EDGES_URTODF, i), (c) => permGet(c.ep, EDGES_URTODF), false);
  T.urtoul = buildMoveTable(N_URTOUL, (c, i) => permSet(c.ep, EDGES_URTOUL, i), (c) => permGet(c.ep, EDGES_URTOUL), false);
  T.ubtodef = buildMoveTable(N_UBTODF, (c, i) => permSet(c.ep, EDGES_UBTODF, i), (c) => permGet(c.ep, EDGES_UBTODF), false);
  // Slice transition (depends only on the set of slice positions, not their order).
  T.sliceMove = new Int32Array(N_SLICE * 18);
  for (let s = 0; s < N_SLICE; s++)
    for (let m = 0; m < 18; m++)
      T.sliceMove[s * 18 + m] = (T.frtobr[(s * 24) * 18 + m] / 24) | 0;
  // Merge URtoUL + UBtoDF into URtoDF (both < 336 in the subgroup).
  T.merge = new Int32Array(336 * 336);
  const a = new Cubie(), b = new Cubie();
  for (let x = 0; x < 336; x++) {
    for (let y = 0; y < 336; y++) {
      permSet(a.ep, EDGES_URTOUL, x);
      permSet(b.ep, EDGES_UBTODF, y);
      let bad = false;
      for (let i = 0; i < 8; i++) {
        if (a.ep[i] !== -1) {
          if (b.ep[i] !== -1) { bad = true; break; }
          b.ep[i] = a.ep[i];
        }
      }
      T.merge[x * 336 + y] = bad ? -1 : permGet(b.ep, EDGES_URTODF);
    }
  }
  // Pruning tables. Phase 1 measures the distance TO the subgroup, whose slice is 494
  // (flip 0, twist 0), so those BFS runs start at index 494, not 0. Each BFS loop is written
  // out with its transition inline so table building stays fast.
  {
    const tab = new Uint8Array(N_FLIP * N_SLICE).fill(255);
    const q = new Int32Array(N_FLIP * N_SLICE);
    tab[SLICE_HOME] = 0; q[0] = SLICE_HOME;
    let head = 0, tail = 1;
    while (head < tail) {
      const cur = q[head++], d = tab[cur] + 1;
      const slice = cur % N_SLICE, flip = (cur / N_SLICE) | 0;
      for (let m = 0; m < 18; m++) {
        const nxt = T.flip[flip * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m];
        if (tab[nxt] === 255) { tab[nxt] = d; q[tail++] = nxt; }
      }
    }
    T.sliceFlip = tab;
  }
  {
    const tab = new Uint8Array(N_TWIST * N_SLICE).fill(255);
    const q = new Int32Array(N_TWIST * N_SLICE);
    tab[SLICE_HOME] = 0; q[0] = SLICE_HOME;
    let head = 0, tail = 1;
    while (head < tail) {
      const cur = q[head++], d = tab[cur] + 1;
      const slice = cur % N_SLICE, twist = (cur / N_SLICE) | 0;
      for (let m = 0; m < 18; m++) {
        const nxt = T.twist[twist * 18 + m] * N_SLICE + T.sliceMove[slice * 18 + m];
        if (tab[nxt] === 255) { tab[nxt] = d; q[tail++] = nxt; }
      }
    }
    T.sliceTwist = tab;
  }
  {
    const tab = new Uint8Array(N_TWIST * N_FLIP).fill(255);
    const q = new Int32Array(N_TWIST * N_FLIP);
    tab[0] = 0; q[0] = 0;
    let head = 0, tail = 1;
    while (head < tail) {
      const cur = q[head++], d = tab[cur] + 1;
      const flip = cur % N_FLIP, twist = (cur / N_FLIP) | 0;
      for (let m = 0; m < 18; m++) {
        const nxt = T.twist[twist * 18 + m] * N_FLIP + T.flip[flip * 18 + m];
        if (tab[nxt] === 255) { tab[nxt] = d; q[tail++] = nxt; }
      }
    }
    T.twistFlip = tab;
  }
  // Phase-2 pruning: (coord, slice-edge order 0..23, parity). In the subgroup FRtoBR is
  // 11856 + order, so the order transition reads the move table at that row.
  for (const [key, coordTable] of [['sliceUrfParity', T.urftodlf], ['sliceUrParity', T.urtodf]]) {
    const tab = new Uint8Array(24 * N_URFTODLF * 2).fill(255);
    const q = new Int32Array(24 * N_URFTODLF * 2);
    tab[0] = 0; q[0] = 0;
    let head = 0, tail = 1;
    while (head < tail) {
      const cur = q[head++], d = tab[cur] + 1;
      const parity = cur % 2;
      const order = ((cur / 2) | 0) % 24;
      const c = (cur / 2 / 24) | 0;
      for (let mi = 0; mi < MOVES2.length; mi++) {
        const m = MOVES2[mi];
        const nxt = (coordTable[c * 18 + m] * 24 + (T.frtobr[(FRTOBR_HOME + order) * 18 + m] % 24)) * 2 + PARITY_MOVE[parity][m];
        if (tab[nxt] === 255) { tab[nxt] = d; q[tail++] = nxt; }
      }
    }
    T[key] = tab;
  }
  T.ready = true;
}

// ---------------------------------------------------------------- the search
const MAXLEN = 22; // never look for a solution longer than this
const EARLY_STOP = 17; // a solution this short is good enough; bank the nodes
let TOTAL_NODES = 400000000; // whole-set node budget; tuned to the wall (see below)

/**
 * Solve one cube. Returns {moves, nodes}. `first` stops at the first solution found
 * (the fallback path). The search is deterministic: it spends at most `nodes` search
 * nodes, in a fixed order, and never reads the clock.
 */
function solveCube(c0, nodes, first) {
  initTables();
  // Hoist the tables into locals: the search reads them on every node.
  const flipM = T.flip, twistM = T.twist, sliceM = T.sliceMove, frtobrM = T.frtobr;
  const urftodlfM = T.urftodlf, urtodfM = T.urtodf, urtoulM = T.urtoul, ubtodefM = T.ubtodef;
  const mergeM = T.merge;
  const pSF = T.sliceFlip, pST = T.sliceTwist, pTF = T.twistFlip;
  const pC2 = T.sliceUrfParity, pE2 = T.sliceUrParity;
  const path = new Int8Array(64);
  let best = null;
  let bestLen = MAXLEN + 1;
  let spent = 0;
  let stop = false;

  function phase2(depth, togo, urtodf, urftodlf, frtobr, parity, last) {
    if (++spent > nodes) { stop = true; return false; }
    if (togo === 0) return urtodf === 0 && urftodlf === 0 && frtobr === FRTOBR_HOME && parity === 0;
    const o = frtobr % 24;
    let d = pE2[(urtodf * 24 + o) * 2 + parity];
    const dc = pC2[(urftodlf * 24 + o) * 2 + parity];
    if (dc > d) d = dc;
    if (d > togo) return false;
    const next = NEXT2[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (phase2(depth + 1, togo - 1,
        urtodfM[urtodf * 18 + m], urftodlfM[urftodlf * 18 + m],
        frtobrM[frtobr * 18 + m], PARITY_MOVE[parity][m], (m / 3) | 0)) return true;
      if (stop) return false;
    }
    return false;
  }

  function startPhase2(d1) {
    let urftodlf = c0.urftodlf, frtobr = c0.frtobr, parity = c0.parity;
    let urtoul = c0.urtoul, ubtodef = c0.ubtodef;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urftodlf = urftodlfM[urftodlf * 18 + m];
      frtobr = frtobrM[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = urtoulM[urtoul * 18 + m];
      ubtodef = ubtodefM[ubtodef * 18 + m];
    }
    const urtodf = mergeM[urtoul * 336 + ubtodef];
    if (urtodf < 0) return;
    const last = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const o = frtobr % 24;
    let d2min = pE2[(urtodf * 24 + o) * 2 + parity];
    const dc = pC2[(urftodlf * 24 + o) * 2 + parity];
    if (dc > d2min) d2min = dc;
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, urtodf, urftodlf, frtobr, parity, last)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        if (first || bestLen <= EARLY_STOP) stop = true;
        return;
      }
      if (stop) return;
    }
  }

  function phase1(depth, togo, flip, twist, slice, last) {
    if (++spent > nodes) { stop = true; return; }
    if (togo === 0) {
      if (flip === 0 && twist === 0 && slice === SLICE_HOME &&
          (depth === 0 || !IN_MOVES2[path[depth - 1]])) startPhase2(depth);
      return;
    }
    let d = pSF[flip * N_SLICE + slice];
    const dTw = pST[twist * N_SLICE + slice];
    if (dTw > d) d = dTw;
    const dTf = pTF[twist * N_FLIP + flip];
    if (dTf > d) d = dTf;
    if (d > togo) return;
    const next = NEXT1[last];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(depth + 1, togo - 1,
        flipM[flip * 18 + m], twistM[twist * 18 + m],
        sliceM[slice * 18 + m], (m / 3) | 0);
      if (stop) return;
    }
  }

  for (let d1 = 0; d1 < bestLen && !stop; d1++) phase1(0, d1, c0.flip, c0.twist, c0.slice, 6);
  return { moves: best, nodes: spent };
}

/** The initial coordinates of a parsed cube. */
function coordsOf(c) {
  const frtobr = permGet(c.ep, EDGES_FRTOBR);
  return {
    flip: flipGet(c), twist: twistGet(c),
    slice: (frtobr / 24) | 0, frtobr,
    urftodlf: permGet(c.cp, CORNERS_URFTODLF),
    urtoul: permGet(c.ep, EDGES_URTOUL),
    ubtodef: permGet(c.ep, EDGES_UBTODF),
    parity: cornerParity(c),
  };
}

// ---------------------------------------------------------------- driver
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
initTables();
let pool = TOTAL_NODES;
const ids = readdirSync(I).sort();
for (let i = 0; i < ids.length; i++) {
  const id = ids[i];
  const cube = Cubie.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  // Deterministic share of the remaining pool: cubes later in the order inherit whatever
  // earlier cubes did not spend (early exits, exhausted trees), never the clock.
  const share = Math.floor(pool / (ids.length - i));
  const res = solveCube(coordsOf(cube), share, false);
  pool -= res.nodes;
  let moves = res.moves;
  if (moves === null) {
    // Safety net: a first-solution search with no node cap always finds one (<= 22 moves).
    moves = solveCube(coordsOf(cube), Infinity, true).moves ?? [];
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
