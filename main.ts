// rubiks-cube-solver-01 entry v2: Kociemba two-phase (cube.mjs / twophase.mjs, cubejs 1.3.2, MIT — see NOTICE)
// searched in 72 exact views of each cube: the 24 whole-cube rotations (views.mjs: cubie-level rotation
// transforms built from 3D geometry) times the cube itself, its inverse and its left-right mirror. Every view is an exact symmetry, so a solution of any view maps back to a solution of
// the cube; the shortest solution found in any view within a fixed per-view node budget is the answer.
// Deterministic: the search counts nodes, never the clock, so two runs write the same bytes.
//
// The inverse view: if moves M solve the inverse cube, the inverse of M solves the cube. The mirror view: the
// cube's left-right mirror image (its facelet string mirrored and the R/L colours relabelled, keeping the centres
// fixed); a move mirrors by swapping R<->L and reversing quarter turns, and if M solves the mirror, its mirror
// solves the cube. The rotation views: conjugating the cube by a rotation R (R then C then R^-1) relabels the
// faces; a move in the rotated frame is the same turn of the rotated face in the original frame.

import { mkdirSync, readdirSync, readFileSync, statSync, writeFileSync } from 'node:fs';
import { join } from 'node:path';
import { Cube, moveName } from './cube.mjs';
import { initTables, solve } from './twophase.mjs';
import { ROTS, conjugate, backMap } from './views.mjs';

const I = process.env.MAKEFUN_INPUT_DIR ?? '/input';
const O = process.env.MAKEFUN_OUTPUT_DIR ?? '/output';

const NODES_PER_VIEW = 1400000;
const NODES_PER_CUBE = 70000000;

const FLIP = [2, 1, 0, 5, 4, 3, 8, 7, 6];

/** The cube's left-right mirror image as a facelet string (positions mirrored, R/L colours relabelled). */
function mirrorFacelets(s) {
  const out = new Array(54);
  for (const face of [0, 2, 3, 5]) for (let i = 0; i < 9; i++) out[9 * face + i] = s[9 * face + FLIP[i]];
  for (let i = 0; i < 9; i++) {
    out[9 * 1 + i] = s[9 * 4 + FLIP[i]];
    out[9 * 4 + i] = s[9 * 1 + FLIP[i]];
  }
  return out.join('').replace(/[RL]/g, (ch) => (ch === 'R' ? 'L' : 'R'));
}

/** A move mirrored: U->U, R<->L, F->F, D->D, B->B, quarter turns reversed. */
const MFACE = [0, 4, 2, 3, 1, 5];
const mirrorMove = (m) => MFACE[(m / 3) | 0] * 3 + (m % 3 === 0 ? 2 : m % 3 === 2 ? 0 : 1);

/** The inverse of a cube in cubie form. */
function inverseCube(c) {
  const inv = new Cube();
  for (let i = 0; i < 8; i++) {
    inv.cp[c.cp[i]] = i;
    inv.co[c.cp[i]] = (3 - c.co[i]) % 3;
  }
  for (let i = 0; i < 12; i++) {
    inv.ep[c.ep[i]] = i;
    inv.eo[c.ep[i]] = (2 - c.eo[i]) % 2;
  }
  return inv;
}

/** The inverse of a move list: reversed, quarter turns reversed. */
const inverseMoves = (moves) =>
  moves.slice().reverse().map((m) => ((m / 3) | 0) * 3 + (m % 3 === 0 ? 2 : m % 3 === 2 ? 0 : 1));

/** The 96 views a cube is searched in, each with the map taking a solution of the view back to one of the cube. */
function views(cube) {
  const out = [];
  for (const rot of ROTS) {
    const V = conjugate(cube, rot);
    out.push({ cube: V, back: (m) => backMap(m, rot) });
    out.push({ cube: inverseCube(V), back: (m) => backMap(inverseMoves(m), rot) });
    const Vm = Cube.fromFacelets(mirrorFacelets(V.toFacelets()));
    out.push({ cube: Vm, back: (m) => backMap(m.map(mirrorMove), rot) });
  }
  return out;
}

initTables();
for (const id of readdirSync(I).sort().filter((d) => statSync(join(I, d)).isDirectory())) {
  const cube = Cube.fromFacelets(readFileSync(join(I, id, 'cube.txt'), 'utf8').trim());
  if (cube === null) throw new Error(`${id}/cube.txt names no cube`);
  let best = null;
  let spent = 0;
  for (const view of views(cube)) {
    const maxLength = best === null ? 22 : best.length - 1;
    if (maxLength < 1 || spent >= NODES_PER_CUBE) break;
    const budget = Math.min(NODES_PER_VIEW, NODES_PER_CUBE - spent);
    const { moves, nodes } = solve(view.cube.clone(), { maxLength, nodes: budget, first: best === null });
    spent += nodes;
    if (moves !== null && (best === null || moves.length < best.length)) {
      const back = view.back(moves);
      if (cube.clone().apply(back).isSolved()) best = back;
    }
  }
  if (best === null) throw new Error(`${id}: no solution found`);
  mkdirSync(join(O, id), { recursive: true });
  writeFileSync(join(O, id, 'solution.txt'), best.map(moveName).join(' ') + '\n');
}
