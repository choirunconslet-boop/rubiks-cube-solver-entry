// Rubik's Cube solver — a two-phase (Kociemba-style) solver written from scratch for
// rubiks-cube-solver-01-run-20261129. One program answers all 10 cubes of a set in a
// single run: node /bot/main.ts reads /input/<id>/cube.txt and writes
// /output/<id>/solution.txt.
//
// Method: classic two-phase search, implemented independently here.
//   Phase 1 reaches the subgroup G1 (all edges and corners oriented, the four
//   middle-slice edges inside the middle slice) by IDA* over the coordinates
//   (twist, flip, slice) with exact joint pruning tables ((slice, twist)
//   and (slice, flip)).
//   Phase 2 solves inside G1 (only U/D quarter turns and R/L/F/B half turns)
//   by IDA* over the coordinates (corner permutation, U/D edge permutation,
//   slice-edge permutation) with exact joint pruning tables ((slice perm,
//   corner perm) and (slice perm, edge perm)).
//   The driver tries phase-1 depths in increasing order; at each depth it
//   enumerates the phase-1 solutions, ranks them by their phase-2 lower
//   bound, and tries the most promising ones first, keeping the best total.
//   All budgets are node counts, never the clock, so two runs write identical
//   bytes. Move tables and pruning tables are generated at startup by breadth
//   first search from the solved state, so the program is deterministic.
//
// Scoring context: every cube is a 16-18 move scramble, par is scramble
// length minus 2 (14-16), and a solution of `m` moves earns
// 200 + 800 * min(1, par/m)^2 points, so shorter is better and anything at
// or under par earns the full 1,000. The house baseline (two-phase 1.0.0)
// takes its first solution of at most 22 moves; this solver searches for
// the shortest total it can find within its node budget, which is what
// beats it.
//
// SPDX-License-Identifier: MIT
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const FACES = 'URFDLB';
// Move m = face * 3 + power: power 0 is a clockwise quarter turn, 1 a half
// turn, 2 a counter-clockwise quarter turn, all as seen looking at the face.
// The six quarter turns below are derived from the cube's geometry:
//   cp[i] is the cubie now at corner position i, and the table lists, for
//   each new position i, the old position its cubie came from; co[i] is the
//   twist added to the cubie arriving at position i (orientation measured
//   against the U/D axis, so U and D turns twist nothing, while R, F, L, B
//   turns twist the corners they move between the U/D layers and the sides).
//   ep/eo are the same for the twelve edges (an F or B turn flips the four
//   edges it moves; U, R, D, L turns flip none).
// Corner positions: 0 URF, 1 UFL, 2 ULB, 3 UBR, 4 DFR, 5 DLF, 6 DBL, 7 DRB.
// Edge positions: 0 UR, 1 UF, 2 UL, 3 UB, 4 DR, 5 DF, 6 DL, 7 DB,
//   8 FR, 9 FL, 10 BL, 11 BR.
const QUARTER = [
  // U: URF<-UBR, UFL<-URF, ULB<-UFL, UBR<-ULB; edges UB->UR->UF->UL->UB.
  { cp: [3, 0, 1, 2, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [3, 0, 1, 2, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // R: URF<-DFR, UBR<-URF, DRB<-UBR, DFR<-DRB; edges UR<-FR, FR<-DR, DR<-BR, BR<-UR.
  { cp: [4, 1, 2, 0, 7, 5, 6, 3], co: [2, 0, 0, 1, 1, 0, 0, 2],
    ep: [8, 1, 2, 3, 11, 5, 6, 7, 4, 9, 10, 0], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // F: URF<-UFL, DFR<-URF, DLF<-DFR, UFL<-DLF; edges UF<-FL, FR<-UF, DF<-FR, FL<-DF.
  { cp: [1, 5, 2, 3, 0, 4, 6, 7], co: [1, 2, 0, 0, 2, 1, 0, 0],
    ep: [0, 9, 2, 3, 4, 8, 6, 7, 1, 5, 10, 11], eo: [0, 1, 0, 0, 0, 1, 0, 0, 1, 1, 0, 0] },
  // D: DFR<-DLF, DRB<-DFR, DBL<-DRB, DLF<-DBL; edges DR<-DF, DB<-DR, DL<-DB, DF<-DL.
  { cp: [0, 1, 2, 3, 5, 6, 7, 4], co: [0, 0, 0, 0, 0, 0, 0, 0],
    ep: [0, 1, 2, 3, 5, 6, 7, 4, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // L: UFL<-ULB, DLF<-UFL, DBL<-DLF, ULB<-DBL; edges UL<-BL, FL<-UL, DL<-FL, BL<-DL.
  { cp: [0, 2, 6, 3, 4, 1, 5, 7], co: [0, 1, 2, 0, 0, 2, 1, 0],
    ep: [0, 1, 10, 3, 4, 5, 9, 7, 8, 2, 6, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] },
  // B: ULB<-UBR, DBL<-ULB, DRB<-DBL, UBR<-DRB; edges UB<-BR, BL<-UB, DB<-BL, BR<-DB.
  { cp: [0, 1, 3, 7, 4, 5, 2, 6], co: [0, 0, 1, 2, 0, 0, 2, 1],
    ep: [0, 1, 2, 11, 4, 5, 6, 10, 8, 9, 3, 7], eo: [0, 0, 0, 1, 0, 0, 0, 1, 0, 0, 1, 1] },
];

const moveName = (m) => FACES[(m / 3) | 0] + ['', '2', "'"][m % 3];

// The ten moves allowed inside G1: U, U2, U', D, D2, D', R2, L2, F2, B2.
const G1 = [0, 1, 2, 9, 10, 11, 4, 13, 7, 16];

// A cubie state: cp/co over the 8 corners, ep/eo over the 12 edges.
const solvedState = () => ({
  cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0],
  ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0],
});
const cloneState = (s) => ({ cp: s.cp.slice(), co: s.co.slice(), ep: s.ep.slice(), eo: s.eo.slice() });

// Apply one quarter turn of face f to state s, in place.
function applyQuarter(s, f) {
  const M = QUARTER[f];
  const ncp = new Array(8); const nco = new Array(8);
  const nep = new Array(12); const neo = new Array(12);
  for (let i = 0; i < 8; i++) {
    const src = M.cp[i];
    ncp[i] = s.cp[src];
    nco[i] = (s.co[src] + M.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    const src = M.ep[i];
    nep[i] = s.ep[src];
    neo[i] = (s.eo[src] + M.eo[i]) % 2;
  }
  s.cp = ncp; s.co = nco; s.ep = nep; s.eo = neo;
}

// Apply move m (face * 3 + power) to state s, in place.
function applyMove(s, m) {
  const f = (m / 3) | 0;
  const times = (m % 3) + 1;
  for (let k = 0; k < times; k++) applyQuarter(s, f);
}

function applyMoves(s, moves) {
  for (const m of moves) applyMove(s, m);
  return s;
}

// ---- Facelet string <-> cubie state (Kociemba's 54-letter order: faces
// U, R, F, D, L, B, nine facelets each, row by row as seen from outside).
// The facelet index of a cubie's facelets, from the net:
//   corner URF is U9, R1, F3; UFL is U7, F1, L3; ULB is U1, L1, B3;
//   UBR is U3, B1, R3; DFR is D3, F9, R7; DLF is D1, L9, F7;
//   DBL is D7, B9, L7; DRB is D9, R9, B7.
//   edge UR is U6, R2; UF is U8, F2; UL is U4, L2; UB is U2, B2;
//   DR is D6, R8; DF is D2, F8; DL is D4, L8; DB is D8, B8;
//   FR is F6, R4; FL is F4, L6; BL is B6, L4; BR is B4, R6.
const faceletIndex = (face, n) => 9 * FACES.indexOf(face) + n - 1;
const CORNER_FACELET = [
  [faceletIndex('U', 9), faceletIndex('R', 1), faceletIndex('F', 3)],
  [faceletIndex('U', 7), faceletIndex('F', 1), faceletIndex('L', 3)],
  [faceletIndex('U', 1), faceletIndex('L', 1), faceletIndex('B', 3)],
  [faceletIndex('U', 3), faceletIndex('B', 1), faceletIndex('R', 3)],
  [faceletIndex('D', 3), faceletIndex('F', 9), faceletIndex('R', 7)],
  [faceletIndex('D', 1), faceletIndex('L', 9), faceletIndex('F', 7)],
  [faceletIndex('D', 7), faceletIndex('B', 9), faceletIndex('L', 7)],
  [faceletIndex('D', 9), faceletIndex('R', 9), faceletIndex('B', 7)],
];
const EDGE_FACELET = [
  [faceletIndex('U', 6), faceletIndex('R', 2)],
  [faceletIndex('U', 8), faceletIndex('F', 2)],
  [faceletIndex('U', 4), faceletIndex('L', 2)],
  [faceletIndex('U', 2), faceletIndex('B', 2)],
  [faceletIndex('D', 6), faceletIndex('R', 8)],
  [faceletIndex('D', 2), faceletIndex('F', 8)],
  [faceletIndex('D', 4), faceletIndex('L', 8)],
  [faceletIndex('D', 8), faceletIndex('B', 8)],
  [faceletIndex('F', 6), faceletIndex('R', 4)],
  [faceletIndex('F', 4), faceletIndex('L', 6)],
  [faceletIndex('B', 6), faceletIndex('L', 4)],
  [faceletIndex('B', 4), faceletIndex('R', 6)],
];
const CORNER_COLOR = ['URF', 'UFL', 'ULB', 'UBR', 'DFR', 'DLF', 'DBL', 'DRB'];
const EDGE_COLOR = ['UR', 'UF', 'UL', 'UB', 'DR', 'DF', 'DL', 'DB', 'FR', 'FL', 'BL', 'BR'];

function fromFacelets(s) {
  if (typeof s !== 'string' || !/^[URFDLB]{54}$/.test(s)) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const c = solvedState();
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    // Orientation: which of the three facelets carries the U/D colour.
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const col1 = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const col2 = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex(
      (cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === col1 && cc[2] === col2);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    c.cp[i] = j;
    c.co[i] = ori;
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
    c.ep[i] = j;
    c.eo[i] = o;
  }
  if (toFacelets(c) !== s) return null;
  return c;
}

function toFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) {
      out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
    }
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) {
      out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
    }
  }
  return out.join('');
}

// ---- Coordinates ----
// twist: the 7 free corner orientations as a base-3 number (the 8th follows
// from the orientation sum being 0 mod 3). flip: the 11 free edge
// orientations as bits (the 12th follows from the parity). slice: the rank
// of the 4 middle-slice edges (FR, FL, BL, BR) among the 12 edge positions,
// combinadic C(p0,1)+C(p1,2)+C(p2,3)+C(p3,4). cornerPerm / edgePermUD /
// slicePerm: Lehmer (factorial) codes of the corner permutation, the
// permutation of the 8 U/D edges, and the permutation of the 4 slice edges.
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320];
const binom = (n, k) => {
  if (k < 0 || k > n) return 0;
  let r = 1;
  for (let i = 0; i < k; i++) r = (r * (n - i)) / (i + 1);
  return r;
};

function twistOf(co) {
  let t = 0;
  for (let i = 0; i < 7; i++) t = t * 3 + co[i];
  return t;
}
function flipOf(eo) {
  let f = 0;
  for (let i = 0; i < 11; i++) f = (f << 1) | eo[i];
  return f;
}
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return binom(pos[0], 1) + binom(pos[1], 2) + binom(pos[2], 3) + binom(pos[3], 4);
}
function permIndex(p) {
  const n = p.length;
  let idx = 0;
  for (let i = 0; i < n; i++) {
    let c = 0;
    for (let j = i + 1; j < n; j++) if (p[j] < p[i]) c++;
    idx = idx * (n - i) + c;
  }
  return idx;
}
function cornerPermOf(cp) { return permIndex(cp); }
function edgePermUDOf(ep) { return permIndex(ep.slice(0, 8)); }
function slicePermOf(ep) { return permIndex([ep[8] - 8, ep[9] - 8, ep[10] - 8, ep[11] - 8]); }

function unrankPerm(idx, n) {
  const avail = [];
  for (let i = 0; i < n; i++) avail.push(i);
  const p = [];
  for (let i = n; i >= 1; i--) {
    const f = FACT[i - 1];
    const c = (idx / f) | 0;
    idx -= c * f;
    p.push(avail.splice(c, 1)[0]);
  }
  return p;
}
function unrankSlice(r) {
  const pos = [];
  let k = 4;
  for (let n = 11; n >= 0 && k > 0; n--) {
    const c = binom(n, k);
    if (r >= c) { pos.push(n); r -= c; k--; }
  }
  return pos.reverse();
}

// Representative states carrying exactly one coordinate value, everything
// else solved — move tables are built by moving these states.
function stateFromTwist(t) {
  const s = solvedState();
  let sum = 0;
  for (let i = 6; i >= 0; i--) { s.co[i] = t % 3; sum += s.co[i]; t = (t / 3) | 0; }
  s.co[7] = (3 - (sum % 3)) % 3;
  return s;
}
function stateFromFlip(f) {
  const s = solvedState();
  let parity = 0;
  for (let i = 0; i < 11; i++) { s.eo[i] = (f >> (10 - i)) & 1; parity += s.eo[i]; }
  s.eo[11] = parity % 2;
  return s;
}
function stateFromSlice(r) {
  const s = solvedState();
  const pos = unrankSlice(r);
  const rest = [];
  for (let i = 0; i < 12; i++) if (!pos.includes(i)) rest.push(i);
  // Slice edges (8..11) sit at pos, the other edges fill the rest in order.
  for (let k = 0; k < 4; k++) s.ep[pos[k]] = 8 + k;
  for (let k = 0; k < 8; k++) s.ep[rest[k]] = k;
  return s;
}
function stateFromCornerPerm(p) {
  const s = solvedState();
  s.cp = unrankPerm(p, 8);
  return s;
}
function stateFromEdgePermUD(p) {
  const s = solvedState();
  const perm = unrankPerm(p, 8);
  for (let i = 0; i < 8; i++) s.ep[i] = perm[i];
  return s;
}
function stateFromSlicePerm(p) {
  const s = solvedState();
  const perm = unrankPerm(p, 4);
  for (let i = 0; i < 4; i++) s.ep[8 + i] = 8 + perm[i];
  return s;
}

// ---- Tables, generated at startup by moving representative states ----
let TW_MOVE, FL_MOVE, SL_MOVE; // phase 1: [coord * 18 + move]
let CP_MOVE, EP_MOVE, SP_MOVE; // phase 2: [coord * 10 + g1 move index]
// Combined pruning tables: a single coordinate's distance is a weak bound
// (phase 1 then proves "no solution" by walking a huge tree), so phase 1
// prunes on (slice, twist) and (slice, flip) jointly, phase 2 on
// (slice perm, corner perm) and (slice perm, edge perm) jointly.
let TW_SL_PRUN, FL_SL_PRUN, CP_SP_PRUN, EP_SP_PRUN;

function buildMoveTable(n, buildState, readCoord, moves) {
  const table = new Uint16Array(n * moves.length);
  for (let v = 0; v < n; v++) {
    const base = buildState(v);
    for (let k = 0; k < moves.length; k++) {
      const s = cloneState(base);
      applyMove(s, moves[k]);
      table[v * moves.length + k] = readCoord(s);
    }
  }
  return table;
}

// Exact distance-to-solved table for a pair of coordinates, by breadth
// first search over the pair's move tables. The pair index is a * nB + b.
// `start` is the pair the solved state has: for the phase-1 pairs that is
// (slice 494, twist/flip 0) — the solved cube's four slice edges sit at
// positions 8..11, whose combinadic rank is 494, not 0 — and for the
// phase-2 pairs it is 0 (identity permutations).
// -1 means unvisited (never happens: every pair value is reachable).
function buildCombinedPruning(moveA, nA, moveB, nB, nMoves, start) {
  const n = nA * nB;
  const prun = new Int8Array(n).fill(-1);
  prun[start] = 0;
  const queue = new Int32Array(n);
  let head = 0, tail = 0;
  queue[tail++] = start;
  while (head < tail) {
    const v = queue[head++];
    const d = prun[v] + 1;
    const a = (v / nB) | 0;
    const b = v - a * nB;
    const baseA = a * nMoves;
    const baseB = b * nMoves;
    for (let m = 0; m < nMoves; m++) {
      const w = moveA[baseA + m] * nB + moveB[baseB + m];
      if (prun[w] < 0) { prun[w] = d; queue[tail++] = w; }
    }
  }
  return prun;
}

function buildTables() {
  const ALL18 = [];
  for (let m = 0; m < 18; m++) ALL18.push(m);
  TW_MOVE = buildMoveTable(2187, stateFromTwist, (s) => twistOf(s.co), ALL18);
  FL_MOVE = buildMoveTable(2048, stateFromFlip, (s) => flipOf(s.eo), ALL18);
  SL_MOVE = buildMoveTable(495, stateFromSlice, (s) => sliceOf(s.ep), ALL18);
  CP_MOVE = buildMoveTable(40320, stateFromCornerPerm, (s) => cornerPermOf(s.cp), G1);
  EP_MOVE = buildMoveTable(40320, stateFromEdgePermUD, (s) => edgePermUDOf(s.ep), G1);
  SP_MOVE = buildMoveTable(24, stateFromSlicePerm, (s) => slicePermOf(s.ep), G1);
  // Pair tables: (slice, twist), (slice, flip), (slice perm, corner perm),
  // (slice perm, edge perm). Slice is the first coordinate in each pair.
  TW_SL_PRUN = buildCombinedPruning(SL_MOVE, 495, TW_MOVE, 2187, 18, 494 * 2187);
  FL_SL_PRUN = buildCombinedPruning(SL_MOVE, 495, FL_MOVE, 2048, 18, 494 * 2048);
  CP_SP_PRUN = buildCombinedPruning(SP_MOVE, 24, CP_MOVE, 40320, 10, 0);
  EP_SP_PRUN = buildCombinedPruning(SP_MOVE, 24, EP_MOVE, 40320, 10, 0);
}

// ---- Searches ----
// Budgets are node counts, so the search is identical on every run.
// The first phase-1 solutions a depth-first search finds are rarely the
// ones with the shortest completion, so the driver enumerates (almost)
// every phase-1 solution of a depth, ranks them by their phase-2 lower
// bound, and tries the most promising ones first, each with a capped
// attempt — a single attempt must never eat the cube's whole budget.
const PER_CUBE_NODES = 30000000; // phase 1 + phase 2, per cube
const MAX_P1_SOLUTIONS = 5000; // phase-1 solutions collected per depth
const TRIED_P1 = 200; // phase-1 solutions tried per depth, best bound first
const ENUM_CAP = 30000000; // nodes spent enumerating one phase-1 depth
const P2_CALL_CAP = 2000000; // nodes spent on one phase-2 attempt
const FIRST_TOTAL_CAP = 25; // the first solution may be this long at most
const FALLBACK_NODES = 20000000; // the always-succeeds fallback search

// Enumerate phase-1 solutions of exactly `target` moves (depth-first,
// pruning by the exact per-coordinate distances; never two moves of one
// face in a row, since those always merge into one move). Appends move
// lists to `out` until `limit` or the node budget runs out.
function enumPhase1(tw, fl, sl, depth, target, lastFace, path, out, limit, budget) {
  if (budget.nodes <= 0 || out.length >= limit) return;
  budget.nodes--;
  if (depth === target) {
    // Phase 1 is done when the cube is in G1: every corner and edge
    // oriented (twist 0, flip 0) and the four slice edges inside the
    // middle slice — whose combinadic rank is 494, not 0.
    if (tw === 0 && fl === 0 && sl === 494) out.push(path.slice());
    return;
  }
  const h = Math.max(TW_SL_PRUN[sl * 2187 + tw], FL_SL_PRUN[sl * 2048 + fl]);
  if (depth + h > target) return;
  for (let m = 0; m < 18; m++) {
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    path.push(m);
    enumPhase1(
      TW_MOVE[tw * 18 + m], FL_MOVE[fl * 18 + m], SL_MOVE[sl * 18 + m],
      depth + 1, target, f, path, out, limit, budget);
    path.pop();
    if (budget.nodes <= 0 || out.length >= limit) return;
  }
}

// Phase-2 depth-first search bounded by maxDepth; returns the depth at
// which the cube is solved, or -1. The caller deepens maxDepth one step
// at a time, so the first solution found is the shortest within the cap.
function searchPhase2(cp, ep, sp, depth, maxDepth, lastFace, path, budget) {
  if (budget.nodes <= 0) return -1;
  budget.nodes--;
  if (cp === 0 && ep === 0 && sp === 0) return depth;
  const h = Math.max(CP_SP_PRUN[sp * 40320 + cp], EP_SP_PRUN[sp * 40320 + ep]);
  if (depth + h > maxDepth) return -1;
  for (let k = 0; k < 10; k++) {
    const m = G1[k];
    const f = (m / 3) | 0;
    if (f === lastFace) continue;
    path.push(m);
    const r = searchPhase2(
      CP_MOVE[cp * 10 + k], EP_MOVE[ep * 10 + k], SP_MOVE[sp * 10 + k],
      depth + 1, maxDepth, f, path, budget);
    if (r >= 0) return r;
    path.pop();
    if (budget.nodes <= 0) return -1;
  }
  return -1;
}

function solvePhase2(cp, ep, sp, maxDepth, budget) {
  const h = Math.max(CP_SP_PRUN[sp * 40320 + cp], EP_SP_PRUN[sp * 40320 + ep]);
  for (let d = h; d <= maxDepth; d++) {
    const path = [];
    if (searchPhase2(cp, ep, sp, 0, d, -1, path, budget) >= 0) return path;
    if (budget.nodes <= 0) return null;
  }
  return null;
}

// Merge adjacent moves of one face (U then U' cancel, U then U is U2, ...).
function simplify(moves) {
  const out = [];
  for (const m of moves) {
    const f = (m / 3) | 0;
    const quarters = (m % 3) + 1;
    const last = out[out.length - 1];
    if (last !== undefined && ((last / 3) | 0) === f) {
      const sum = (((last % 3) + 1 + quarters) % 4);
      out.pop();
      if (sum !== 0) out.push(f * 3 + (sum - 1));
    } else {
      out.push(m);
    }
  }
  return out;
}

// Solve one cube: try phase-1 depths from the lower bound upward. At each
// depth, enumerate the phase-1 solutions, rank them by their phase-2 lower
// bound (the cheapest signal of a short completion), and try the most
// promising ones first, keeping the best total. Phase-1 depth never needs
// to pass 12, phase-2 depth never 18. Each attempt draws from the cube's
// node budget through a capped sub-budget, so no single attempt can starve
// the rest of the search.
function solveCube(state) {
  const tw0 = twistOf(state.co);
  const fl0 = flipOf(state.eo);
  const sl0 = sliceOf(state.ep);
  const h1 = Math.max(TW_SL_PRUN[sl0 * 2187 + tw0], FL_SL_PRUN[sl0 * 2048 + fl0]);
  const budget = { nodes: PER_CUBE_NODES };
  let best = 99;
  let bestSeq = null;
  for (let d1 = h1; d1 <= 12 && d1 < best; d1++) {
    // Enumerate this depth's phase-1 solutions with its own cap, so one
    // depth cannot eat the cube's whole budget.
    const ebStart = Math.min(ENUM_CAP, budget.nodes);
    const eb = { nodes: ebStart };
    const sols = [];
    enumPhase1(tw0, fl0, sl0, 0, d1, -1, [], sols, MAX_P1_SOLUTIONS, eb);
    budget.nodes -= (ebStart - eb.nodes);
    // Rank by phase-2 lower bound, cheapest first.
    const scored = [];
    for (const s1 of sols) {
      const st = applyMoves(cloneState(state), s1);
      const cp2 = cornerPermOf(st.cp);
      const ep2 = edgePermUDOf(st.ep);
      const sp2 = slicePermOf(st.ep);
      const h2 = Math.max(CP_SP_PRUN[sp2 * 40320 + cp2], EP_SP_PRUN[sp2 * 40320 + ep2]);
      scored.push([h2, s1, cp2, ep2, sp2]);
    }
    scored.sort((a, b) => a[0] - b[0]);
    let tried = 0;
    for (const [h2, s1, cp2, ep2, sp2] of scored) {
      // Ranked, so once the bound alone cannot beat the best, stop.
      if (d1 + h2 >= best) break;
      // The first solution may be up to FIRST_TOTAL_CAP long; after that
      // only a strictly shorter total is worth searching for.
      const totalCap = best === 99 ? FIRST_TOTAL_CAP : best - 1;
      const pbStart = Math.min(P2_CALL_CAP, budget.nodes);
      const pb = { nodes: pbStart };
      const s2 = solvePhase2(cp2, ep2, sp2, totalCap - d1, pb);
      budget.nodes -= (pbStart - pb.nodes);
      if (s2 !== null) {
        const merged = simplify(s1.concat(s2));
        if (merged.length < best) { best = merged.length; bestSeq = merged; }
        if (best <= d1 + 1) break;
      }
      if (++tried >= TRIED_P1 || budget.nodes <= 0) break;
    }
    if (budget.nodes <= 0) break;
    if (best <= d1 + 1) break;
  }
  if (bestSeq === null) bestSeq = fallbackSolve(state);
  return bestSeq;
}

// Fallback that always finds a solution: the first phase-1 solutions at
// increasing depth, each with a capped phase-2 completion up to depth 18.
// (Phase 1 needs at most 12 moves and phase 2 at most 18, so this cannot
// fail on a legal cube; it only runs when the main budget ran out.)
function fallbackSolve(state) {
  const tw0 = twistOf(state.co);
  const fl0 = flipOf(state.eo);
  const sl0 = sliceOf(state.ep);
  const h1 = Math.max(TW_SL_PRUN[sl0 * 2187 + tw0], FL_SL_PRUN[sl0 * 2048 + fl0]);
  const budget = { nodes: FALLBACK_NODES };
  for (let d1 = h1; d1 <= 12; d1++) {
    const ebStart = Math.min(ENUM_CAP, budget.nodes);
    const eb = { nodes: ebStart };
    const sols = [];
    enumPhase1(tw0, fl0, sl0, 0, d1, -1, [], sols, 5, eb);
    budget.nodes -= (ebStart - eb.nodes);
    for (const s1 of sols) {
      const st = applyMoves(cloneState(state), s1);
      const pbStart = Math.min(1000000, budget.nodes);
      const pb = { nodes: pbStart };
      const s2 = solvePhase2(
        cornerPermOf(st.cp), edgePermUDOf(st.ep), slicePermOf(st.ep), 18, pb);
      budget.nodes -= (pbStart - pb.nodes);
      if (s2 !== null) return simplify(s1.concat(s2));
      if (budget.nodes <= 0) return [];
    }
    if (budget.nodes <= 0) return [];
  }
  return [];
}

// ---- Run: one pass over every instance in /input ----
const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

buildTables();
for (const id of readdirSync(I).sort()) {
  let seq = [];
  try {
    const facelets = readFileSync(join(I, id, 'cube.txt'), 'utf8').trim();
    const state = fromFacelets(facelets);
    if (state !== null) seq = solveCube(state);
  } catch {
    seq = [];
  }
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), seq.map(moveName).join(' ') + '\n');
}
