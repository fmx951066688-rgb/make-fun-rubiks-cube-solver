// main.ts -- Rubik's Cube solver for make.fun bounty rubiks-cube-solver-01-run-20261206.
//
// Kociemba's two-phase algorithm, implemented from scratch in this file:
//   * cubie-level cube model (the 6 face turns, Kociemba facelet order),
//   * phase-1 coordinates (corner twist, edge flip, UD-slice position) and
//     phase-2 coordinates (corner permutation, UD-edge permutation, slice
//     permutation), with every move table derived from the face turns,
//   * pruning tables built by breadth-first search at startup
//     (twist+flip, slice+twist, slice+flip, corner+slice, edge+slice),
//   * iterative-deepening search: a depth-first phase-1 search that tries a
//     phase-2 search at every state inside the subgroup G1, keeping the
//     shortest solution found within a fixed node budget.
//
// The search budget is counted in nodes, never in wall-clock time, so two
// executions on the same input produce byte-identical output. No network,
// no clock reads, no randomness. Node 22 runs this file as-is (erasable
// TypeScript: it is plain JavaScript syntax).
//
// Usage: node main.ts  (reads /input/<id>/cube.txt, writes
// /output/<id>/solution.txt; MAKEFUN_INPUT_DIR / MAKEFUN_OUTPUT_DIR
// override the directories, as in the kit's starter.)

import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

// ---------------------------------------------------------------- tunables
// Nodes (phase-1 + phase-2 search steps) allowed for one cube in total,
// counting every pass. Tune after measuring: larger finds shorter solutions.
const NODE_BUDGET_PER_CUBE = 2000000;
// Nodes allowed for the first-solution pass (pass A).
const PASS_A_CAP = 1000000;
// When phase 1 reaches G1, try phase 2 there and do not extend phase 1 any
// deeper from that state.
const PRUNE_AT_G1 = true;
// Use the joint twist+flip pruning table in phase 1 (stronger pruning, but
// it costs the most startup time to build by BFS).
const USE_TWISTFLIP = true;
// MAKEFUN_DEBUG=1 prints per-cube node counts and solution lengths to stderr.
const DEBUG = process.env.MAKEFUN_DEBUG === '1';

// ---------------------------------------------------------------- cube model
// Faces U R F D L B, numbered 0..5. A move is face*3 + power, power 0 a
// clockwise quarter turn, 1 a half turn, 2 a counter-clockwise quarter turn.
const FACES = 'URFDLB';
const OPP = [3, 4, 5, 0, 1, 2]; // opposite face

// The six face turns as cubie permutations / orientation changes.
// Corners URF UFL ULB UBR DFR DLF DBL DRB; edges UR UF UL UB DR DF DL DB
// FR FL BL BR. newCp[i] = cp[cpM[i]], newCo[i] = (co[cpM[i]] + coM[i]) % 3,
// and the same shape for edges (mod 2).
const BASIC_CP = [
  [3, 0, 1, 2, 4, 5, 6, 7],
  [4, 1, 2, 0, 7, 5, 6, 3],
  [1, 5, 2, 3, 0, 4, 6, 7],
  [0, 1, 2, 3, 5, 6, 7, 4],
  [0, 2, 6, 3, 4, 1, 5, 7],
  [0, 1, 3, 7, 4, 5, 2, 6],
];
const BASIC_CO = [
  [0, 0, 0, 0, 0, 0, 0, 0],
  [2, 0, 0, 1, 1, 0, 0, 2],
  [1, 2, 0, 0, 2, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 2, 0, 0, 2, 1, 0],
  [0, 0, 1, 2, 0, 0, 2, 1],
];
const BASIC_EP = [
  [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11],
  [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0],
  [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11],
  [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11],
  [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11],
  [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7],
];
const BASIC_EO = [
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
  [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1],
];

// Facelet positions (0-based) of each corner / edge, Kociemba order.
const CORNER_FACELET = [
  [8, 9, 20], [6, 18, 38], [0, 36, 47], [2, 45, 11],
  [29, 26, 15], [27, 44, 24], [33, 53, 42], [35, 17, 51],
];
const EDGE_FACELET = [
  [5, 10], [7, 19], [3, 37], [1, 46],
  [32, 16], [28, 25], [30, 43], [34, 52],
  [23, 12], [21, 41], [50, 39], [48, 14],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

// The name of move number m: U, U2, U', R, ...
function moveName(m) {
  return FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];
}

// The cube a 54-letter facelet string names, as cubie arrays, or null.
function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const ep = new Array(12);
  const eo = new Array(12);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2,
    );
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const seenE = new Set();
  for (let i = 0; i < 12; i++) {
    const a = s[EDGE_FACELET[i][0]];
    const b = s[EDGE_FACELET[i][1]];
    let j = EDGE_COLOR.findIndex((ec) => ec[0] === a && ec[1] === b);
    let o = 0;
    if (j < 0) {
      j = EDGE_COLOR.findIndex((ec) => ec[0] === b && ec[1] === a);
      o = 1;
    }
    if (j < 0 || seenE.has(j)) return null;
    seenE.add(j);
    ep[i] = j;
    eo[i] = o;
  }
  return { cp, co, ep, eo };
}

// ---------------------------------------------------------------- coordinates
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];

// Lehmer code of a permutation p of length n (values 0..n-1).
function permIndex(p, n) {
  let idx = 0;
  for (let i = 0; i < n - 1; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx = idx * (n - i) + c;
  }
  return idx;
}
// Inverse of permIndex: fills p[0..n-1] from idx.
function permOfIndex(idx, n, p) {
  const used = new Array(n).fill(false);
  let rem = idx;
  for (let i = 0; i < n; i++) {
    const f = FACT[n - 1 - i];
    const L = (rem / f) | 0;
    rem -= L * f;
    let k = -1;
    for (let v = 0; v < n; v++) {
      if (!used[v]) {
        k++;
        if (k === L) {
          p[i] = v;
          used[v] = true;
          break;
        }
      }
    }
  }
  return p;
}

// Corner twist: co[0..6] as a base-3 number, 0..2186.
function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function coOfTwist(t, co) {
  let s = 0;
  for (let i = 6; i >= 0; i--) {
    co[i] = t % 3;
    s += co[i];
    t = (t / 3) | 0;
  }
  co[7] = (3 - (s % 3)) % 3;
  return co;
}
// Edge flip: eo[0..10] as a base-2 number, 0..2047.
function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = f * 2 + eo[i];
  return f;
}
function eoOfFlip(f, eo) {
  let s = 0;
  for (let i = 10; i >= 0; i--) {
    eo[i] = f & 1;
    s += eo[i];
    f >>= 1;
  }
  eo[11] = s % 2;
  return eo;
}

// UD-slice coordinate: the positions of the 4 middle-layer edges
// (FR FL BL BR, ep values 8..11) among the 12 edge positions, 0..494.
// Index 0 is the solved placement [8,9,10,11].
const SLICE_POS = [];
const SLICE_MASK2IDX = new Int16Array(4096).fill(-1);
{
  for (let mask = 0; mask < 4096; mask++) {
    let pc = 0;
    for (let b = 0; b < 12; b++) if (mask & (1 << b)) pc++;
    if (pc !== 4) continue;
    const pos = [];
    for (let b = 0; b < 12; b++) if (mask & (1 << b)) pos.push(b);
    SLICE_MASK2IDX[mask] = SLICE_POS.length;
    SLICE_POS.push(pos);
  }
  const solvedMask = (1 << 8) | (1 << 9) | (1 << 10) | (1 << 11);
  const j = SLICE_MASK2IDX[solvedMask];
  if (j !== 0) {
    const tmp = SLICE_POS[0];
    SLICE_POS[0] = SLICE_POS[j];
    SLICE_POS[j] = tmp;
    SLICE_MASK2IDX.fill(-1);
    for (let i = 0; i < SLICE_POS.length; i++) {
      let m = 0;
      for (const p of SLICE_POS[i]) m |= 1 << p;
      SLICE_MASK2IDX[m] = i;
    }
  }
}
function sliceOf(ep) {
  let mask = 0;
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) mask |= 1 << i;
  return SLICE_MASK2IDX[mask];
}
// A representative edge permutation with the slice edges at the positions
// of coordinate s (in order FR FL BL BR) and the other edges in order.
function epOfSlice(s, ep) {
  const pos = SLICE_POS[s];
  let si = 0;
  let ri = 0;
  for (let i = 0; i < 12; i++) {
    if (si < 4 && pos[si] === i) {
      ep[i] = 8 + si;
      si++;
    } else {
      ep[i] = ri;
      ri++;
    }
  }
  return ep;
}

// Scratch arrays for applying face turns to single cubie arrays.
const _cp = new Array(8);
const _co = new Array(8);
const _ep = new Array(12);
const _eo = new Array(12);
function applyFaceCp(cp, f) {
  const b = BASIC_CP[f];
  for (let i = 0; i < 8; i++) _cp[i] = cp[b[i]];
  for (let i = 0; i < 8; i++) cp[i] = _cp[i];
}
function applyFaceCo(co, f) {
  const b = BASIC_CP[f];
  const c = BASIC_CO[f];
  for (let i = 0; i < 8; i++) _co[i] = (co[b[i]] + c[i]) % 3;
  for (let i = 0; i < 8; i++) co[i] = _co[i];
}
function applyFaceEp(ep, f) {
  const b = BASIC_EP[f];
  for (let i = 0; i < 12; i++) _ep[i] = ep[b[i]];
  for (let i = 0; i < 12; i++) ep[i] = _ep[i];
}
function applyFaceEo(eo, f) {
  const b = BASIC_EP[f];
  const c = BASIC_EO[f];
  for (let i = 0; i < 12; i++) _eo[i] = (eo[b[i]] + c[i]) % 2;
  for (let i = 0; i < 12; i++) eo[i] = _eo[i];
}
// Apply move m (face*3+power) to one cubie array via its face function.
function applyMoveTo(fn, arr, m) {
  const f = (m / 3) | 0;
  const p = m % 3;
  for (let k = 0; k <= p; k++) fn(arr, f);
}

// ---------------------------------------------------------------- move tables
// Phase-2 moves: U U2 U' D D2 D' R2 L2 F2 B2 (move numbers).
const P2 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

let TWIST_MOVE; // Int16Array 2187*18
let FLIP_MOVE; // Int16Array 2048*18
let SLICE_MOVE; // Int16Array 495*18
let CP_MOVE; // Uint16Array 40320*10 (phase-2 moves only)
let EP_MOVE; // Uint16Array 40320*10
let SP_MOVE; // Uint8Array 24*10

function buildMoveTables() {
  TWIST_MOVE = new Int16Array(2187 * 18);
  {
    const co = new Array(8);
    const w = new Array(8);
    for (let t = 0; t < 2187; t++) {
      coOfTwist(t, co);
      for (let m = 0; m < 18; m++) {
        for (let i = 0; i < 8; i++) w[i] = co[i];
        applyMoveTo(applyFaceCo, w, m);
        TWIST_MOVE[t * 18 + m] = twistOf(w);
      }
    }
  }
  FLIP_MOVE = new Int16Array(2048 * 18);
  {
    const eo = new Array(12);
    const w = new Array(12);
    for (let f = 0; f < 2048; f++) {
      eoOfFlip(f, eo);
      for (let m = 0; m < 18; m++) {
        for (let i = 0; i < 12; i++) w[i] = eo[i];
        applyMoveTo(applyFaceEo, w, m);
        FLIP_MOVE[f * 18 + m] = flipOf(w);
      }
    }
  }
  SLICE_MOVE = new Int16Array(495 * 18);
  {
    const ep = new Array(12);
    const w = new Array(12);
    for (let s = 0; s < 495; s++) {
      epOfSlice(s, ep);
      for (let m = 0; m < 18; m++) {
        for (let i = 0; i < 12; i++) w[i] = ep[i];
        applyMoveTo(applyFaceEp, w, m);
        SLICE_MOVE[s * 18 + m] = sliceOf(w);
      }
    }
  }
  CP_MOVE = new Uint16Array(40320 * 10);
  {
    const cp = new Array(8);
    const w = new Array(8);
    for (let c = 0; c < 40320; c++) {
      permOfIndex(c, 8, cp);
      for (let pi = 0; pi < 10; pi++) {
        for (let i = 0; i < 8; i++) w[i] = cp[i];
        applyMoveTo(applyFaceCp, w, P2[pi]);
        CP_MOVE[c * 10 + pi] = permIndex(w, 8);
      }
    }
  }
  EP_MOVE = new Uint16Array(40320 * 10);
  {
    const ep = new Array(12);
    const w = new Array(12);
    for (let e = 0; e < 40320; e++) {
      permOfIndex(e, 8, ep);
      ep[8] = 8;
      ep[9] = 9;
      ep[10] = 10;
      ep[11] = 11;
      for (let pi = 0; pi < 10; pi++) {
        for (let i = 0; i < 12; i++) w[i] = ep[i];
        applyMoveTo(applyFaceEp, w, P2[pi]);
        EP_MOVE[e * 10 + pi] = permIndex(w, 8);
      }
    }
  }
  SP_MOVE = new Uint8Array(24 * 10);
  {
    const ep = new Array(12);
    const w = new Array(12);
    const tmp = new Array(4);
    const sp = new Array(4);
    for (let s = 0; s < 24; s++) {
      for (let i = 0; i < 8; i++) ep[i] = i;
      permOfIndex(s, 4, tmp);
      for (let i = 0; i < 4; i++) ep[8 + i] = tmp[i] + 8;
      for (let pi = 0; pi < 10; pi++) {
        for (let i = 0; i < 12; i++) w[i] = ep[i];
        applyMoveTo(applyFaceEp, w, P2[pi]);
        for (let i = 0; i < 4; i++) sp[i] = w[8 + i] - 8;
        SP_MOVE[s * 10 + pi] = permIndex(sp, 4);
      }
    }
  }
}

// ---------------------------------------------------------------- pruning tables
// Distance-to-solved tables, built by breadth-first search from the solved
// state. A table entry is the exact number of moves (in its coordinate
// pair) still needed to reach the solved pair.
let TF_PRUN; // Int8Array 2187*2048 : twist x flip
let ST_PRUN; // Int8Array 495*2187  : slice x twist
let SF_PRUN; // Int8Array 495*2048  : slice x flip
let CS_PRUN; // Int8Array 40320*24  : corner perm x slice perm (phase 2)
let ES_PRUN; // Int8Array 40320*24  : UD-edge perm x slice perm (phase 2)

function buildPruningTables() {
  if (USE_TWISTFLIP) {
    TF_PRUN = new Int8Array(2187 * 2048).fill(-1);
    const q = new Int32Array(2187 * 2048);
    let qh = 0;
    let qt = 0;
    q[qt++] = 0;
    TF_PRUN[0] = 0;
    while (qh < qt) {
      const idx = q[qh++];
      const tw = idx >> 11;
      const fl = idx & 2047;
      const d = TF_PRUN[idx];
      const tb = tw * 18;
      const fb = fl * 18;
      for (let m = 0; m < 18; m++) {
        const nidx = (TWIST_MOVE[tb + m] << 11) | FLIP_MOVE[fb + m];
        if (TF_PRUN[nidx] === -1) {
          TF_PRUN[nidx] = d + 1;
          q[qt++] = nidx;
        }
      }
    }
  }
  ST_PRUN = new Int8Array(495 * 2187).fill(-1);
  {
    const q = new Int32Array(495 * 2187);
    let qh = 0;
    let qt = 0;
    q[qt++] = 0;
    ST_PRUN[0] = 0;
    while (qh < qt) {
      const idx = q[qh++];
      const sl = (idx / 2187) | 0;
      const tw = idx % 2187;
      const d = ST_PRUN[idx];
      const sb = sl * 18;
      const tb = tw * 18;
      for (let m = 0; m < 18; m++) {
        const nidx = SLICE_MOVE[sb + m] * 2187 + TWIST_MOVE[tb + m];
        if (ST_PRUN[nidx] === -1) {
          ST_PRUN[nidx] = d + 1;
          q[qt++] = nidx;
        }
      }
    }
  }
  SF_PRUN = new Int8Array(495 * 2048).fill(-1);
  {
    const q = new Int32Array(495 * 2048);
    let qh = 0;
    let qt = 0;
    q[qt++] = 0;
    SF_PRUN[0] = 0;
    while (qh < qt) {
      const idx = q[qh++];
      const sl = idx >> 11;
      const fl = idx & 2047;
      const d = SF_PRUN[idx];
      const sb = sl * 18;
      const fb = fl * 18;
      for (let m = 0; m < 18; m++) {
        const nidx = (SLICE_MOVE[sb + m] << 11) | FLIP_MOVE[fb + m];
        if (SF_PRUN[nidx] === -1) {
          SF_PRUN[nidx] = d + 1;
          q[qt++] = nidx;
        }
      }
    }
  }
  CS_PRUN = new Int8Array(40320 * 24).fill(-1);
  {
    const q = new Int32Array(40320 * 24);
    let qh = 0;
    let qt = 0;
    q[qt++] = 0;
    CS_PRUN[0] = 0;
    while (qh < qt) {
      const idx = q[qh++];
      const cp = (idx / 24) | 0;
      const sp = idx % 24;
      const d = CS_PRUN[idx];
      const cb = cp * 10;
      const sb = sp * 10;
      for (let pi = 0; pi < 10; pi++) {
        const nidx = CP_MOVE[cb + pi] * 24 + SP_MOVE[sb + pi];
        if (CS_PRUN[nidx] === -1) {
          CS_PRUN[nidx] = d + 1;
          q[qt++] = nidx;
        }
      }
    }
  }
  ES_PRUN = new Int8Array(40320 * 24).fill(-1);
  {
    const q = new Int32Array(40320 * 24);
    let qh = 0;
    let qt = 0;
    q[qt++] = 0;
    ES_PRUN[0] = 0;
    while (qh < qt) {
      const idx = q[qh++];
      const ep = (idx / 24) | 0;
      const sp = idx % 24;
      const d = ES_PRUN[idx];
      const eb = ep * 10;
      const sb = sp * 10;
      for (let pi = 0; pi < 10; pi++) {
        const nidx = EP_MOVE[eb + pi] * 24 + SP_MOVE[sb + pi];
        if (ES_PRUN[nidx] === -1) {
          ES_PRUN[nidx] = d + 1;
          q[qt++] = nidx;
        }
      }
    }
  }
  if (DEBUG) {
    const report = (name, t) => {
      let mx = 0;
      let un = 0;
      for (let i = 0; i < t.length; i++) {
        if (t[i] === -1) un++;
        else if (t[i] > mx) mx = t[i];
      }
      console.error(`prun ${name}: max=${mx} unvisited=${un}`);
    };
    if (USE_TWISTFLIP) report('twistFlip', TF_PRUN);
    report('sliceTwist', ST_PRUN);
    report('sliceFlip', SF_PRUN);
    report('cornerSlice', CS_PRUN);
    report('edgeSlice', ES_PRUN);
  }
}

// Phase-1 heuristic: moves still needed to reach G1 (lower bound).
function h1(tw, fl, sl) {
  let h = ST_PRUN[sl * 2187 + tw];
  const b = SF_PRUN[(sl << 11) | fl];
  if (b > h) h = b;
  if (USE_TWISTFLIP) {
    const c = TF_PRUN[(tw << 11) | fl];
    if (c > h) h = c;
  }
  return h;
}
// Phase-2 heuristic: moves still needed to solve from inside G1.
function h2(cp, ep, sp) {
  const a = CS_PRUN[cp * 24 + sp];
  const b = ES_PRUN[ep * 24 + sp];
  return a > b ? a : b;
}

function initTables() {
  buildMoveTables();
  buildPruningTables();
}

// ---------------------------------------------------------------- search state
// Search state for the cube currently being solved. Everything is driven by
// node counts, so the result depends only on the input cube.
let S_nodes = 0;
let S_cap = 0;
let S_aborted = false;
let S_best = null; // array of move numbers, or null
let S_bestLen = Infinity;
let S_curLimit = 22; // best total length still worth looking for, minus 1
let S_d1limit = 12; // phase-1 depth limit for the current pass
let S_stopAtFirst = true;
let S_p2path = [];
let S_initCp;
let S_initCo;
let S_initEp;
let S_initEo;

// Scratch cubie arrays for replaying a phase-1 path.
const R_cp = new Array(8);
const R_co = new Array(8);
const R_ep = new Array(12);
const R_eo = new Array(12);
// Apply one face turn to the replay scratch arrays.
function replayFace(f) {
  const bcp = BASIC_CP[f];
  const bco = BASIC_CO[f];
  const bep = BASIC_EP[f];
  const beo = BASIC_EO[f];
  for (let i = 0; i < 8; i++) {
    _cp[i] = R_cp[bcp[i]];
    _co[i] = (R_co[bcp[i]] + bco[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    _ep[i] = R_ep[bep[i]];
    _eo[i] = (R_eo[bep[i]] + beo[i]) % 2;
  }
  for (let i = 0; i < 8; i++) {
    R_cp[i] = _cp[i];
    R_co[i] = _co[i];
  }
  for (let i = 0; i < 12; i++) {
    R_ep[i] = _ep[i];
    R_eo[i] = _eo[i];
  }
}
// Phase-2 coordinates of the cube reached by `path` from the initial cube:
// [corner perm index, UD-edge perm index, slice perm index].
const _sp4 = new Array(4);
function replayPhase2Coords(path) {
  for (let i = 0; i < 8; i++) {
    R_cp[i] = S_initCp[i];
    R_co[i] = S_initCo[i];
  }
  for (let i = 0; i < 12; i++) {
    R_ep[i] = S_initEp[i];
    R_eo[i] = S_initEo[i];
  }
  for (let k = 0; k < path.length; k++) {
    const m = path[k];
    const f = (m / 3) | 0;
    const p = m % 3;
    for (let j = 0; j <= p; j++) replayFace(f);
  }
  for (let i = 0; i < 4; i++) _sp4[i] = R_ep[8 + i] - 8;
  return [permIndex(R_cp, 8), permIndex(R_ep, 8), permIndex(_sp4, 4)];
}

// Phase-2 depth-first search inside G1. `path` collects the phase-2 moves.
// Returns true when the state (cp, ep, sp) is solved within maxDepth moves.
function p2(cp, ep, sp, depth, lastFace, path, maxDepth) {
  const h = h2(cp, ep, sp);
  if (h === 0) return true;
  if (depth + h > maxDepth) return false;
  if (++S_nodes > S_cap) {
    S_aborted = true;
    return false;
  }
  for (let pi = 0; pi < 10; pi++) {
    const m = P2[pi];
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPP[lastFace] && face < lastFace) continue;
    const ncp = CP_MOVE[cp * 10 + pi];
    const nep = EP_MOVE[ep * 10 + pi];
    const nsp = SP_MOVE[sp * 10 + pi];
    if (depth + 1 + h2(ncp, nep, nsp) > maxDepth) continue;
    path.push(m);
    if (p2(ncp, nep, nsp, depth + 1, face, path, maxDepth)) return true;
    path.pop();
    if (S_aborted) return false;
  }
  return false;
}

// Phase-2 search with iterative deepening: the shortest phase-2 solution
// of length at most `limit`, or null. Small depths are tried first, so the
// first solution found is the shortest one for this G1 state.
function p2search(cp, ep, sp, limit) {
  const h = h2(cp, ep, sp);
  for (let D = h; D <= limit; D++) {
    S_p2path.length = 0;
    if (p2(cp, ep, sp, 0, -1, S_p2path, D)) return S_p2path.slice();
    if (S_aborted) return null;
  }
  return null;
}

// Phase-1 depth-first search, bounded by the phase-1 depth limit
// S_d1limit (no cube is further than 12 moves from G1). `h` is the
// phase-1 heuristic at this node. At a G1 state it tries phase 2 with the
// remaining total budget S_curLimit, keeping the shortest solution found
// in S_best. Returns true when the search should stop at once (first
// solution found and S_stopAtFirst set).
function p1(tw, fl, sl, h, depth, lastFace, path) {
  if (h === 0) {
    // Inside G1: try to finish with phase-2 moves.
    const coords = replayPhase2Coords(path);
    const limit = S_curLimit - depth;
    if (limit >= 0) {
      const sol2 = p2search(coords[0], coords[1], coords[2], limit);
      if (sol2 !== null) {
        S_best = path.concat(sol2);
        S_bestLen = S_best.length;
        if (S_stopAtFirst) return true;
        S_curLimit = S_bestLen - 1;
      }
      if (S_aborted) return false;
    }
    if (PRUNE_AT_G1) return false;
  }
  if (depth + h > S_d1limit) return false;
  if (depth >= 12) return false; // no cube is further than 12 moves from G1
  if (++S_nodes > S_cap) {
    S_aborted = true;
    return false;
  }
  for (let m = 0; m < 18; m++) {
    const face = (m / 3) | 0;
    if (face === lastFace) continue;
    if (lastFace >= 0 && face === OPP[lastFace] && face < lastFace) continue;
    const ntw = TWIST_MOVE[tw * 18 + m];
    const nfl = FLIP_MOVE[fl * 18 + m];
    const nsl = SLICE_MOVE[sl * 18 + m];
    const nh = h1(ntw, nfl, nsl);
    if (depth + 1 + nh > S_d1limit) continue;
    path.push(m);
    if (p1(ntw, nfl, nsl, nh, depth + 1, face, path)) return true;
    path.pop();
    if (S_aborted) return false;
  }
  return false;
}

// Solve one cube (cubie arrays). Returns an array of move numbers, or null.
//
// Strategy: two passes over one phase-1 enumeration. Phase 1 is bounded by
// its own depth (at most 12 moves to G1); at every G1 state, phase 2 is
// searched by iterative deepening for the shortest finish within the
// remaining total budget. Pass A stops at the first solution of at most 22
// moves. Pass B re-runs the enumeration with the total budget tightened to
// one less than the best length found, keeping the shortest solution the
// node budget allows. Every pass is cut off by a node count, never by the
// clock.
function solveCube(cube) {
  S_initCp = cube.cp.slice();
  S_initCo = cube.co.slice();
  S_initEp = cube.ep.slice();
  S_initEo = cube.eo.slice();
  const tw = twistOf(cube.co);
  const fl = flipOf(cube.eo);
  const sl = sliceOf(cube.ep);
  if (tw === 0 && fl === 0 && sl === 0) {
    // Already in G1: phase 2 alone, iterative deepening on its length.
    const cpI = permIndex(cube.cp, 8);
    const epI = permIndex(cube.ep, 8);
    for (let i = 0; i < 4; i++) _sp4[i] = cube.ep[8 + i] - 8;
    const spI = permIndex(_sp4, 4);
    const h = h2(cpI, epI, spI);
    let used = 0;
    for (let D = h; D <= 22; D++) {
      S_nodes = 0;
      S_aborted = false;
      S_cap = NODE_BUDGET_PER_CUBE - used;
      S_p2path.length = 0;
      if (p2(cpI, epI, spI, 0, -1, S_p2path, D)) return S_p2path.slice();
      used += S_nodes;
      if (used > NODE_BUDGET_PER_CUBE) break;
    }
    return null;
  }
  const h0 = h1(tw, fl, sl);
  if (DEBUG) console.error(`  h0=${h0}`);
  let best = null;
  let bestLen = Infinity;
  let used = 0;
  // Pass A: first solution of at most 22 moves.
  S_nodes = 0;
  S_aborted = false;
  S_best = null;
  S_bestLen = Infinity;
  S_curLimit = 22;
  S_d1limit = 12;
  S_cap = PASS_A_CAP;
  S_stopAtFirst = true;
  p1(tw, fl, sl, h0, 0, -1, []);
  used += S_nodes;
  if (DEBUG) console.error(`  passA nodes=${S_nodes} aborted=${S_aborted} found=${S_best !== null}`);
  if (S_best !== null) {
    best = S_best;
    bestLen = S_best.length;
  }
  if (best === null) {
    // Fallback with a longer total, only if pass A found nothing.
    S_nodes = 0;
    S_aborted = false;
    S_best = null;
    S_bestLen = Infinity;
    S_curLimit = 26;
    S_d1limit = 12;
    S_cap = Math.max(0, NODE_BUDGET_PER_CUBE - used);
    S_stopAtFirst = true;
    p1(tw, fl, sl, h0, 0, -1, []);
    used += S_nodes;
    if (DEBUG) console.error(`  fallback nodes=${S_nodes} aborted=${S_aborted} found=${S_best !== null}`);
    if (S_best !== null) {
      best = S_best;
      bestLen = S_best.length;
    }
  }
  if (best === null) return null;
  // Pass B: shorten. Re-run the enumeration with the total budget set to
  // one less than the best length; the budget tightens further every time
  // a shorter solution turns up.
  if (used < NODE_BUDGET_PER_CUBE) {
    S_nodes = 0;
    S_aborted = false;
    S_best = null;
    S_bestLen = Infinity;
    S_curLimit = bestLen - 1;
    S_d1limit = Math.min(12, bestLen - 1);
    S_cap = NODE_BUDGET_PER_CUBE - used;
    S_stopAtFirst = false;
    p1(tw, fl, sl, h0, 0, -1, []);
    used += S_nodes;
    if (DEBUG) console.error(`  passB nodes=${S_nodes} aborted=${S_aborted} found=${S_best !== null}`);
    if (S_best !== null) {
      best = S_best;
      bestLen = S_best.length;
    }
  }
  S_nodes = used;
  return best;
}

// Verify that `moves` solves `cube` (cheap safety net).
function verifies(cube, moves) {
  const cp = cube.cp.slice();
  const co = cube.co.slice();
  const ep = cube.ep.slice();
  const eo = cube.eo.slice();
  for (const m of moves) {
    const f = (m / 3) | 0;
    const p = m % 3;
    for (let k = 0; k <= p; k++) {
      const bcp = BASIC_CP[f];
      const bco = BASIC_CO[f];
      const bep = BASIC_EP[f];
      const beo = BASIC_EO[f];
      for (let i = 0; i < 8; i++) {
        _cp[i] = cp[bcp[i]];
        _co[i] = (co[bcp[i]] + bco[i]) % 3;
      }
      for (let i = 0; i < 12; i++) {
        _ep[i] = ep[bep[i]];
        _eo[i] = (eo[bep[i]] + beo[i]) % 2;
      }
      for (let i = 0; i < 8; i++) {
        cp[i] = _cp[i];
        co[i] = _co[i];
      }
      for (let i = 0; i < 12; i++) {
        ep[i] = _ep[i];
        eo[i] = _eo[i];
      }
    }
  }
  for (let i = 0; i < 8; i++) if (cp[i] !== i || co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (ep[i] !== i || eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------- main
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

initTables();
for (const id of readdirSync(I).sort()) {
  const text = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
  const cube = fromFacelets(text);
  let moves = [];
  if (cube !== null) {
    const sol = solveCube(cube);
    if (sol !== null && verifies(cube, sol)) moves = sol;
    if (DEBUG) {
      console.error(`${id}: ${moves.length} moves, nodes=${S_nodes}`);
    }
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), moves.map(moveName).join(' ') + '\n');
}
