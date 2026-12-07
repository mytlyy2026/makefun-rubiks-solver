// My own Kociemba two-phase Rubik's cube solver, written from scratch in this
// session. No code is copied from any existing solver: the cube geometry is
// derived from 3D coordinates, the move tables and pruning tables are built at
// startup by breadth-first search, and the search is my own iterative-deepening
// two-phase driver with node-count budgets (deterministic: no clock, no random).
//
// Cube conventions (Kociemba facelet string, faces U R F D L B):
//   corners URF UFL ULB UBR DFR DLF DBL DRB (0..7)
//   edges   UR UF UL UB DR DF DL DB FR FL BL BR (0..11)
// A move is face*3+power, power 0 = quarter turn clockwise as seen looking at
// the face, 1 = half turn, 2 = counter-clockwise quarter turn.

const FACES = 'URFDLB';
const MOVE_NAMES = [];
for (let f = 0; f < 6; f++) for (const p of ['', '2', "'"]) MOVE_NAMES.push(FACES[f] + p);

// ---------------------------------------------------------------- 3D geometry
// A facelet is (face, row, col) as seen from outside that face, U up for the
// side faces, F at the bottom of U's picture and at the top of D's. Its 3D
// position and outward normal follow from that viewing rule.
function faceletXYZ(face, r, c) {
  switch (face) {
    case 0: return [-1 + c, 1, -1 + r]; // U: top row is the B side
    case 1: return [1, 1 - r, 1 - c]; // R
    case 2: return [-1 + c, 1 - r, 1]; // F
    case 3: return [-1 + c, -1, 1 - r]; // D: top row is the F side
    case 4: return [-1, 1 - r, -1 + c]; // L
    default: return [1 - c, 1 - r, -1]; // B
  }
}
const FACE_NORMAL = [[0, 1, 0], [1, 0, 0], [0, 0, 1], [0, -1, 0], [-1, 0, 0], [0, 0, -1]];
// A clockwise quarter turn as seen from outside the face: rotation by -90
// degrees about the outward axis (right-hand rule).
const ROTATE = [
  (x, y, z) => [-z, y, x], // U: -90 about +y
  (x, y, z) => [x, z, -y], // R: -90 about +x
  (x, y, z) => [y, -x, z], // F: -90 about +z
  (x, y, z) => [z, y, -x], // D: +90 about +y (clockwise seen from below)
  (x, y, z) => [x, -z, y], // L: +90 about +x
  (x, y, z) => [-y, x, z], // B: +90 about +z
];
const FACE_AXIS = [1, 0, 2, 1, 0, 2]; // which coordinate the face turns about
const FACE_SIGN = [1, 1, 1, -1, -1, -1]; // the layer's coordinate value

// The permutation of the 54 facelets under each face's clockwise quarter turn:
// perm[i] = j means the sticker at facelet i moves to facelet j.
function buildFaceletPerms() {
  const pos = new Array(54);
  const nrm = new Array(54);
  for (let f = 0; f < 6; f++) {
    for (let r = 0; r < 3; r++) {
      for (let c = 0; c < 3; c++) {
        const i = 9 * f + 3 * r + c;
        pos[i] = faceletXYZ(f, r, c);
        nrm[i] = FACE_NORMAL[f];
      }
    }
  }
  const keyOf = new Map();
  for (let i = 0; i < 54; i++) keyOf.set(pos[i] + '|' + nrm[i], i);
  const perms = [];
  for (let f = 0; f < 6; f++) {
    const rot = ROTATE[f];
    const axis = FACE_AXIS[f];
    const sign = FACE_SIGN[f];
    const perm = new Array(54);
    for (let i = 0; i < 54; i++) {
      if (pos[i][axis] !== sign) {
        perm[i] = i;
        continue;
      }
      const p = rot(pos[i][0], pos[i][1], pos[i][2]);
      const n = rot(nrm[i][0], nrm[i][1], nrm[i][2]);
      perm[i] = keyOf.get(p + '|' + n);
    }
    perms.push(perm);
  }
  return perms;
}

// ---------------------------------------------------------------- cubie model
// Corner facelets: [U/D facelet, then the other two in the colour order of
// CORNER_COLOR]. Edge facelets: [U/D facelet (F/B for middle edges), other].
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
const SOLVED_FACELETS = 'UUUUUUUUURRRRRRRRRFFFFFFFFFDDDDDDDDDLLLLLLLLLBBBBBBBBB';

// A cube state: cp/co (8 corners), ep/eo (12 edges). Multiplying a state by a
// move m means: newCubie[to] = oldCubie[m.cp[to]], orientation adds m.co[to].
function multiplyCorner(cp, co, m) {
  const ncp = new Array(8);
  const nco = new Array(8);
  for (let to = 0; to < 8; to++) {
    const from = m.cp[to];
    ncp[to] = cp[from];
    nco[to] = (co[from] + m.co[to]) % 3;
  }
  return [ncp, nco];
}
function multiplyEdge(ep, eo, m) {
  const nep = new Array(12);
  const neo = new Array(12);
  for (let to = 0; to < 12; to++) {
    const from = m.ep[to];
    nep[to] = ep[from];
    neo[to] = (eo[from] + m.eo[to]) % 2;
  }
  return [nep, neo];
}

function cubeFromFacelets(s) {
  if (typeof s !== 'string' || s.length !== 54) return null;
  for (let i = 0; i < 6; i++) if (s[9 * i + 4] !== FACES[i]) return null;
  const cp = new Array(8);
  const co = new Array(8);
  const seenC = new Set();
  for (let i = 0; i < 8; i++) {
    let ori = 0;
    while (ori < 3 && s[CORNER_FACELET[i][ori]] !== 'U' && s[CORNER_FACELET[i][ori]] !== 'D') ori++;
    if (ori === 3) return null;
    const a = s[CORNER_FACELET[i][(ori + 1) % 3]];
    const b = s[CORNER_FACELET[i][(ori + 2) % 3]];
    const j = CORNER_COLOR.findIndex((cc) => cc[0] === s[CORNER_FACELET[i][ori]] && cc[1] === a && cc[2] === b);
    if (j < 0 || seenC.has(j)) return null;
    seenC.add(j);
    cp[i] = j;
    co[i] = ori;
  }
  const ep = new Array(12);
  const eo = new Array(12);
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
  const cube = { cp, co, ep, eo };
  if (cubeToFacelets(cube) !== s) return null;
  return cube;
}

function cubeToFacelets(c) {
  const out = new Array(54);
  for (let i = 0; i < 6; i++) out[9 * i + 4] = FACES[i];
  for (let i = 0; i < 8; i++) {
    for (let n = 0; n < 3; n++) out[CORNER_FACELET[i][(n + c.co[i]) % 3]] = CORNER_COLOR[c.cp[i]][n];
  }
  for (let i = 0; i < 12; i++) {
    for (let n = 0; n < 2; n++) out[EDGE_FACELET[i][(n + c.eo[i]) % 2]] = EDGE_COLOR[c.ep[i]][n];
  }
  return out.join('');
}

function solvedCube() {
  return { cp: [0, 1, 2, 3, 4, 5, 6, 7], co: [0, 0, 0, 0, 0, 0, 0, 0], ep: [0, 1, 2, 3, 4, 5, 6, 7, 8, 9, 10, 11], eo: [0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0] };
}

// The six quarter-turn moves, derived from the facelet geometry above: apply
// the face's facelet permutation to the solved cube and read off the cubies.
function buildBasicMoves() {
  const perms = buildFaceletPerms();
  const moves = [];
  for (let f = 0; f < 6; f++) {
    const perm = perms[f];
    const facelets = new Array(54);
    for (let i = 0; i < 54; i++) facelets[perm[i]] = SOLVED_FACELETS[i];
    const c = cubeFromFacelets(facelets.join(''));
    if (c === null) throw new Error('geometry produced no cube for face ' + FACES[f]);
    moves.push(c);
  }
  return moves;
}
const BASIC = buildBasicMoves();

// Apply move number m (face*3+power) to a cube state, returning a new state.
function applyMove(c, m) {
  let cp = c.cp;
  let co = c.co;
  let ep = c.ep;
  let eo = c.eo;
  const times = (m % 3) + 1;
  const base = BASIC[(m / 3) | 0];
  for (let k = 0; k < times; k++) {
    [cp, co] = multiplyCorner(cp, co, base);
    [ep, eo] = multiplyEdge(ep, eo, base);
  }
  return { cp, co, ep, eo };
}

function isSolved(c) {
  for (let i = 0; i < 8; i++) if (c.cp[i] !== i || c.co[i] !== 0) return false;
  for (let i = 0; i < 12; i++) if (c.ep[i] !== i || c.eo[i] !== 0) return false;
  return true;
}

// ---------------------------------------------------------------- combinatorics
const FACT = [1, 1, 2, 6, 24, 120, 720, 5040, 40320, 362880, 3628800, 39916800, 479001600];
function cnk(n, k) {
  if (k < 0 || k > n) return 0;
  if (k > n - k) k = n - k;
  let s = 1;
  for (let i = 0; i < k; i++) s = (s * (n - i)) / (i + 1);
  return s;
}
// Rank of the sorted position set `pos` (k positions among n).
// fwd: rank = sum C(pos[i], i+1); the first k positions rank 0.
// rev: rank = sum C(n-1-pos[k-1-i], i+1); the last k positions rank 0.
// Each coordinate uses the variant whose solved arrangement ranks 0.
function combRank(pos, n, rev) {
  let r = 0;
  const k = pos.length;
  for (let i = 0; i < k; i++) {
    r += rev ? cnk(n - 1 - pos[k - 1 - i], i + 1) : cnk(pos[i], i + 1);
  }
  return r;
}
// Inverse of combRank.
function combUnrank(rank, k, n, rev) {
  const q = new Array(k);
  let x = k - 1;
  for (let j = n - 1; j >= 0 && x >= 0; j--) {
    const c = cnk(j, x + 1);
    if (rank >= c) {
      q[x] = j;
      rank -= c;
      x--;
    }
  }
  if (!rev) return q;
  const pos = new Array(k);
  for (let i = 0; i < k; i++) pos[i] = n - 1 - q[k - 1 - i];
  return pos;
}
// Lehmer-code rank of a permutation of 0..k-1.
function permRank(p) {
  let r = 0;
  for (let i = 0; i < p.length; i++) {
    let smaller = 0;
    for (let j = i + 1; j < p.length; j++) if (p[j] < p[i]) smaller++;
    r += smaller * FACT[p.length - 1 - i];
  }
  return r;
}
function permUnrank(rank, k) {
  const items = [];
  for (let i = 0; i < k; i++) items.push(i);
  const p = new Array(k);
  for (let i = 0; i < k; i++) {
    const f = FACT[k - 1 - i];
    const q = (rank / f) | 0;
    rank -= q * f;
    p[i] = items.splice(q, 1)[0];
  }
  return p;
}

// ---------------------------------------------------------------- coordinates
// twist: base-3 digits of co[0..6]. flip: base-2 digits of eo[0..10].
function twistOf(co) {
  let v = 0;
  for (let i = 0; i < 7; i++) v = 3 * v + co[i];
  return v;
}
function flipOf(eo) {
  let v = 0;
  for (let i = 0; i < 11; i++) v = 2 * v + eo[i];
  return v;
}
// slice: combinadic rank of the positions of the 4 UD-slice edges (8..11);
// the solved arrangement (positions 8..11) ranks 0.
function sliceOf(ep) {
  const pos = [];
  for (let i = 0; i < 12; i++) if (ep[i] >= 8) pos.push(i);
  return combRank(pos, 12, true);
}
// FRtoBR: slice*24 + Lehmer rank of the slice edges in position order.
function frToBrOf(ep) {
  const pos = [];
  const vals = [];
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 8) {
      pos.push(i);
      vals.push(ep[i] - 8);
    }
  }
  return combRank(pos, 12, true) * 24 + permRank(vals);
}
// URFtoDLF: corners 0..5 among 8 positions: comb rank * 720 + Lehmer rank.
function urfToDlfOf(cp) {
  const pos = [];
  const vals = [];
  for (let i = 0; i < 8; i++) {
    if (cp[i] >= 0 && cp[i] <= 5) {
      pos.push(i);
      vals.push(cp[i]);
    }
  }
  return combRank(pos, 8, false) * 720 + permRank(vals);
}
// URtoUL: edges 0..2 among 12 positions: comb rank * 6 + Lehmer rank.
function urToUlOf(ep) {
  const pos = [];
  const vals = [];
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 0 && ep[i] <= 2) {
      pos.push(i);
      vals.push(ep[i]);
    }
  }
  return combRank(pos, 12, false) * 6 + permRank(vals);
}
// UBtoDF: edges 3..5 among 12 positions.
function ubToDfOf(ep) {
  const pos = [];
  const vals = [];
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 3 && ep[i] <= 5) {
      pos.push(i);
      vals.push(ep[i] - 3);
    }
  }
  return combRank(pos, 12, false) * 6 + permRank(vals);
}
// URtoDF: edges 0..5 among 12 positions; only meaningful inside G1, where the
// six edges sit in positions 0..7 (28 combinations * 720 = 20160 states).
function urToDfOf(ep) {
  const pos = [];
  const vals = [];
  for (let i = 0; i < 12; i++) {
    if (ep[i] >= 0 && ep[i] <= 5) {
      pos.push(i);
      vals.push(ep[i]);
    }
  }
  return combRank(pos, 12, false) * 720 + permRank(vals);
}
function cornerParity(cp) {
  let s = 0;
  for (let i = 1; i < 8; i++) for (let j = 0; j < i; j++) if (cp[j] > cp[i]) s++;
  return s % 2;
}

// Set a cube's corners/edges from a coordinate value (the other cubies are
// placed in a fixed canonical fill; only the tracked cubies matter).
function setTwist(c, v) {
  let sum = 0;
  for (let i = 6; i >= 0; i--) {
    c.co[i] = v % 3;
    v = (v / 3) | 0;
    sum += c.co[i];
  }
  c.co[7] = (3 - (sum % 3)) % 3;
}
function setFlip(c, v) {
  let sum = 0;
  for (let i = 10; i >= 0; i--) {
    c.eo[i] = v % 2;
    v = (v / 2) | 0;
    sum += c.eo[i];
  }
  c.eo[11] = (2 - (sum % 2)) % 2;
}
// Place the tracked edges (values lo..hi) from a combined coordinate:
// index = combRank(positions) * fact(k) + permRank(order). `rev` selects the
// reversed combination ranking (used for the slice edges).
function setEdgeSubset(c, index, lo, hi, rev) {
  const k = hi - lo + 1;
  const comb = (index / FACT[k]) | 0;
  const perm = permUnrank(index % FACT[k], k);
  const pos = combUnrank(comb, k, 12, rev);
  for (let i = 0; i < 12; i++) c.ep[i] = -1;
  for (let t = 0; t < k; t++) c.ep[pos[t]] = lo + perm[t];
}
function setCornerSubset(c, index, lo, hi, rev) {
  const k = hi - lo + 1;
  const comb = (index / FACT[k]) | 0;
  const perm = permUnrank(index % FACT[k], k);
  const pos = combUnrank(comb, k, 8, rev);
  for (let i = 0; i < 8; i++) c.cp[i] = -1;
  for (let t = 0; t < k; t++) c.cp[pos[t]] = lo + perm[t];
}

// ---------------------------------------------------------------- move tables
// Phase 2 uses only these ten moves: quarter turns of U/D and half turns of
// R/F/L/B (the moves that keep the cube inside G1).
const MOVES2 = [0, 1, 2, 4, 7, 9, 10, 11, 13, 16];
const IN_MOVES2 = new Uint8Array(18);
for (const m of MOVES2) IN_MOVES2[m] = 1;
// PARITY_MOVE[p][m]: corner parity after move m (quarter turns flip it).
const PARITY_MOVE = [
  [1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1, 1, 0, 1],
  [0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0, 0, 1, 0],
];

// After a move of face f, the next move may not repeat that face, and of an
// opposite pair only the lower face may follow the higher one (U then D is
// allowed, D then U is not) — the usual duplicate-sequence elimination.
function allowedAfter(lastFace) {
  const out = [];
  for (let f = 0; f < 6; f++) {
    if (lastFace === 6) {
      for (let p = 0; p < 3; p++) out.push(f * 3 + p);
    } else if (f !== lastFace && f !== lastFace - 3) {
      for (let p = 0; p < 3; p++) out.push(f * 3 + p);
    }
  }
  return out;
}
const NEXT1 = [];
for (let last = 0; last < 7; last++) NEXT1.push(allowedAfter(last));
const NEXT2 = [];
for (let last = 0; last < 7; last++) {
  NEXT2.push(MOVES2.filter((m) => last === 6 || ((m / 3) | 0) !== last && ((m / 3) | 0) !== last - 3));
}

const N_TWIST = 2187;
const N_FLIP = 2048;
const N_FRTOBR = 11880;
const N_SLICE = 495;
const N_SLICE2 = 24;
const N_URFTODLF = 20160;
const N_URTODF = 20160;
const N_URTOUL = 1320;
const N_UBTODF = 1320;

const T = {}; // all tables, built once by initTables()

function buildMoveTable(size, setFn, getFn) {
  const table = new Int32Array(size * 18);
  const c = solvedCube();
  for (let i = 0; i < size; i++) {
    setFn(c, i);
    for (let m = 0; m < 18; m++) {
      const moved = applyMove(c, m);
      table[i * 18 + m] = getFn(moved);
    }
  }
  return table;
}

function buildPruningTable(size, moves, nextFn, root = 0) {
  const table = new Uint8Array(size).fill(255);
  table[root] = 0;
  const queue = new Int32Array(size);
  queue[0] = root;
  let head = 0;
  let tail = 1;
  while (head < tail) {
    const cur = queue[head++];
    const d = table[cur];
    for (let k = 0; k < moves.length; k++) {
      const m = moves[k];
      const nxt = nextFn(cur, m);
      if (nxt < 0 || table[nxt] !== 255) continue;
      table[nxt] = d + 1;
      queue[tail++] = nxt;
    }
  }
  return table;
}

function initTables() {
  if (T.ready) return T;
  // Coordinate move tables.
  T.twist = buildMoveTable(N_TWIST, (c, v) => setTwist(c, v), (c) => twistOf(c.co));
  T.flip = buildMoveTable(N_FLIP, (c, v) => setFlip(c, v), (c) => flipOf(c.eo));
  T.frToBr = buildMoveTable(N_FRTOBR, (c, v) => setEdgeSubset(c, v, 8, 11, true), (c) => frToBrOf(c.ep));
  T.urfToDlf = buildMoveTable(N_URFTODLF, (c, v) => setCornerSubset(c, v, 0, 5), (c) => urfToDlfOf(c.cp));
  T.urToUl = buildMoveTable(N_URTOUL, (c, v) => setEdgeSubset(c, v, 0, 2), (c) => urToUlOf(c.ep));
  T.ubToDf = buildMoveTable(N_UBTODF, (c, v) => setEdgeSubset(c, v, 3, 5), (c) => ubToDfOf(c.ep));
  // URtoDF transitions only under phase-2 moves (outside G1 the coordinate
  // is undefined); other columns stay -1 and are never used.
  T.urToDf = new Int32Array(N_URTODF * 18).fill(-1);
  {
    const c = solvedCube();
    for (let i = 0; i < N_URTODF; i++) {
      setEdgeSubset(c, i, 0, 5);
      for (const m of MOVES2) T.urToDf[i * 18 + m] = urToDfOf(applyMove(c, m).ep);
    }
  }
  // Slice-only transition (the slice combination moves independently of which
  // slice edge sits where) and slice-permutation transition inside G1.
  T.slice = new Int32Array(N_SLICE * 18);
  for (let i = 0; i < N_SLICE; i++) {
    for (let m = 0; m < 18; m++) T.slice[i * 18 + m] = (T.frToBr[(i * 24) * 18 + m] / 24) | 0;
  }
  T.slice2 = new Int32Array(N_SLICE2 * 18);
  for (let i = 0; i < N_SLICE2; i++) {
    for (let m = 0; m < 18; m++) T.slice2[i * 18 + m] = T.frToBr[i * 18 + m] % 24;
  }
  // Merge table: (URtoUL, UBtoDF) -> URtoDF for a cube in G1.
  T.merge = new Int32Array(336 * 336);
  {
    const a = solvedCube();
    const b = solvedCube();
    for (let x = 0; x < 336; x++) {
      for (let y = 0; y < 336; y++) {
        setEdgeSubset(a, x, 0, 2);
        setEdgeSubset(b, y, 3, 5);
        let bad = false;
        for (let i = 0; i < 12; i++) {
          if (a.ep[i] !== -1 && b.ep[i] !== -1) {
            bad = true;
            break;
          }
          if (a.ep[i] === -1 && b.ep[i] !== -1) a.ep[i] = b.ep[i];
        }
        T.merge[x * 336 + y] = bad ? -1 : urToDfOf(a.ep);
      }
    }
  }
  const allMoves = [];
  for (let m = 0; m < 18; m++) allMoves.push(m);
  // Phase-1 pruning tables: distance to G1 from (flip, slice), (twist, slice)
  // and (flip, twist) — the search uses the strongest of the three.
  T.sliceFlip = buildPruningTable(N_FLIP * N_SLICE, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const flip = (i / N_SLICE) | 0;
    return T.flip[flip * 18 + m] * N_SLICE + T.slice[slice * 18 + m];
  });
  T.sliceTwist = buildPruningTable(N_TWIST * N_SLICE, allMoves, (i, m) => {
    const slice = i % N_SLICE;
    const twist = (i / N_SLICE) | 0;
    return T.twist[twist * 18 + m] * N_SLICE + T.slice[slice * 18 + m];
  });
  T.flipTwist = buildPruningTable(N_FLIP * N_TWIST, allMoves, (i, m) => {
    const twist = i % N_TWIST;
    const flip = (i / N_TWIST) | 0;
    return T.flip[flip * 18 + m] * N_TWIST + T.twist[twist * 18 + m];
  });
  // Phase-2 pruning tables: distance to solved inside G1 from (corner perm,
  // slice perm, parity) and (edge perm, slice perm, parity).
  T.sliceUrfParity = buildPruningTable(N_SLICE2 * N_URFTODLF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice2 = ((i / 2) | 0) % N_SLICE2;
    const urf = ((i / 2 / N_SLICE2) | 0);
    return (T.urfToDlf[urf * 18 + m] * N_SLICE2 + T.slice2[slice2 * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.sliceUrParity = buildPruningTable(N_SLICE2 * N_URTODF * 2, MOVES2, (i, m) => {
    const parity = i % 2;
    const slice2 = ((i / 2) | 0) % N_SLICE2;
    const ur = ((i / 2 / N_SLICE2) | 0);
    return (T.urToDf[ur * 18 + m] * N_SLICE2 + T.slice2[slice2 * 18 + m]) * 2 + PARITY_MOVE[parity][m];
  });
  T.ready = true;
  return T;
}

// ---------------------------------------------------------------- the search
const dist1 = (flip, twist, slice) => {
  const a = T.sliceFlip[flip * N_SLICE + slice];
  const b = T.sliceTwist[twist * N_SLICE + slice];
  const c = T.flipTwist[flip * N_TWIST + twist];
  return a > b ? (a > c ? a : c) : (b > c ? b : c);
};
// Short-circuit test: is the phase-1 distance at most `togo`? Stops at the
// first table that already exceeds the budget.
const dist1Within = (flip, twist, slice, togo) => {
  if (T.sliceFlip[flip * N_SLICE + slice] > togo) return false;
  if (T.sliceTwist[twist * N_SLICE + slice] > togo) return false;
  return T.flipTwist[flip * N_TWIST + twist] <= togo;
};
const dist2 = (ur, urf, slice2, parity) => {
  const a = T.sliceUrParity[(ur * N_SLICE2 + slice2) * 2 + parity];
  const b = T.sliceUrfParity[(urf * N_SLICE2 + slice2) * 2 + parity];
  return a > b ? a : b;
};
const dist2Within = (ur, urf, slice2, parity, togo) => {
  if (T.sliceUrParity[(ur * N_SLICE2 + slice2) * 2 + parity] > togo) return false;
  return T.sliceUrfParity[(urf * N_SLICE2 + slice2) * 2 + parity] <= togo;
};

// Solve one cube. `budget` is a node budget (deterministic). Returns
// { moves: number[] | null, nodes }.
function solveCube(cube, budget, opts = {}) {
  initTables();
  const flip0 = flipOf(cube.eo);
  const twist0 = twistOf(cube.co);
  const slice0 = sliceOf(cube.ep);
  const frtobr0 = frToBrOf(cube.ep);
  const urf0 = urfToDlfOf(cube.cp);
  const urtoul0 = urToUlOf(cube.ep);
  const ubtodf0 = ubToDfOf(cube.ep);
  const parity0 = cornerParity(cube.cp);
  const maxD1 = opts.maxD1 ?? 13;
  const maxTotal = opts.maxTotal ?? 22;

  const path = new Int8Array(64);
  let best = null;
  let bestLen = maxTotal + 1;
  let spent = 0;
  let stop = false;
  const stats = { p1nodes: 0, p2nodes: 0, p1byDepth: {} };

  // Phase 2: depth-first search inside G1 for exactly `togo` more moves.
  function phase2(depth, togo, ur, urf, slice2, parity, lastFace) {
    if (++spent > budget) {
      stop = true;
      return false;
    }
    stats.p2nodes++;
    if (togo === 0) return ur === 0 && urf === 0 && slice2 === 0 && parity === 0;
    if (!dist2Within(ur, urf, slice2, parity, togo)) return false;
    const next = NEXT2[lastFace];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      if (
        phase2(
          depth + 1,
          togo - 1,
          T.urToDf[ur * 18 + m],
          T.urfToDlf[urf * 18 + m],
          T.slice2[slice2 * 18 + m],
          PARITY_MOVE[parity][m],
          (m / 3) | 0,
        )
      ) {
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  // From a phase-1 solution of length d1, run phase 2 for increasing depth
  // while the total stays below the best solution so far.
  function startPhase2(d1) {
    let urf = urf0;
    let frtobr = frtobr0;
    let parity = parity0;
    let urtoul = urtoul0;
    let ubtodf = ubtodf0;
    for (let i = 0; i < d1; i++) {
      const m = path[i];
      urf = T.urfToDlf[urf * 18 + m];
      frtobr = T.frToBr[frtobr * 18 + m];
      parity = PARITY_MOVE[parity][m];
      urtoul = T.urToUl[urtoul * 18 + m];
      ubtodf = T.ubToDf[ubtodf * 18 + m];
    }
    const ur = T.merge[urtoul * 336 + ubtodf];
    const slice2 = frtobr % 24;
    const lastFace = d1 === 0 ? 6 : (path[d1 - 1] / 3) | 0;
    const d2min = dist2(ur, urf, slice2, parity);
    for (let d2 = d2min; d1 + d2 < bestLen; d2++) {
      if (phase2(d1, d2, ur, urf, slice2, parity, lastFace)) {
        best = Array.from(path.subarray(0, d1 + d2));
        bestLen = d1 + d2;
        return true;
      }
      if (stop) return false;
    }
    return false;
  }

  // Phase 1: enumerate move sequences of length exactly `togo` that reach G1.
  // `onReach` is called for each one (with its depth in `path`).
  function phase1(depth, togo, flip, twist, slice, lastFace, onReach) {
    if (++spent > budget) {
      stop = true;
      return;
    }
    stats.p1nodes++;
    if (togo === 0) {
      if (dist1(flip, twist, slice) === 0) onReach(depth);
      return;
    }
    if (!dist1Within(flip, twist, slice, togo)) return;
    const next = NEXT1[lastFace];
    for (let k = 0; k < next.length; k++) {
      const m = next[k];
      path[depth] = m;
      phase1(
        depth + 1,
        togo - 1,
        T.flip[flip * 18 + m],
        T.twist[twist * 18 + m],
        T.slice[slice * 18 + m],
        (m / 3) | 0,
        onReach,
      );
      if (stop) return;
    }
  }

  // Stage 1: find a first solution, then keep improving it while the budget
  // lasts. Phase-1 depth grows from 0; for every phase-1 solution, phase 2
  // tries increasing depths below the current best length. A phase-1 solution
  // whose last move is already a phase-2 move is skipped (phase 2 would have
  // found that sequence one move earlier).
  for (let d1 = 0; d1 <= maxD1 && d1 < bestLen && !stop; d1++) {
    const spentBefore = spent;
    phase1(0, d1, flip0, twist0, slice0, 6, (depth) => {
      if (depth > 0 && IN_MOVES2[path[depth - 1]]) return;
      startPhase2(depth);
    });
    if (opts.onD1) opts.onD1(d1, spent - spentBefore, spent, bestLen);
  }
  return { moves: best, nodes: Math.min(spent, budget), stats };
}

function solveFacelets(facelets, budget, opts) {
  const cube = cubeFromFacelets(facelets);
  if (cube === null) return { moves: null, nodes: 0, error: 'not a cube' };
  return solveCube(cube, budget, opts);
}

// ---------------------------------------------------------------- driver
// Reads every instance under the input directory (default /input, overridable
// with MAKEFUN_INPUT_DIR like the kit starter) and writes one solution per
// instance. The search budget is a fixed node count, so two runs of this
// program write byte-identical outputs.
import { mkdirSync, readdirSync, readFileSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';

const INPUT_DIR = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const OUTPUT_DIR = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';
const NODE_BUDGET = 52000000;
const MAX_PHASE1_DEPTH = 13;

initTables();
for (const id of readdirSync(INPUT_DIR).sort()) {
  if (!/^i[0-9]{3}$/.test(id)) continue;
  const facelets = readFileSync(join(INPUT_DIR, id, 'cube.txt'), 'utf8').trim();
  const { moves } = solveFacelets(facelets, NODE_BUDGET, { maxD1: MAX_PHASE1_DEPTH });
  const text = moves ? moves.map((m) => MOVE_NAMES[m]).join(' ') : '';
  mkdirSync(join(OUTPUT_DIR, id), { recursive: true });
  writeFileSync(join(OUTPUT_DIR, id, 'solution.txt'), text + '\n');
}
