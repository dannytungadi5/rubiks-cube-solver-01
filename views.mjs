// 24-rotation (+mirror) view machinery for the two-phase solver.
import { Cube } from './cube.mjs';

// Face normals: FACES = 'URFDLB' -> U=+y, R=+x, F=+z, D=-y, L=-x, B=-z
export const FN = [[0,1,0],[1,0,0],[0,0,1],[0,-1,0],[-1,0,0],[0,0,-1]];
// Cubie position coords (x=R,y=U,z=F)
const CPOS = [[1,1,1],[-1,1,1],[-1,1,-1],[1,1,-1],[1,-1,1],[-1,-1,1],[-1,-1,-1],[1,-1,-1]];
const EPOS = [[1,1,0],[0,1,1],[-1,1,0],[0,1,-1],[1,-1,0],[0,-1,1],[-1,-1,0],[0,-1,-1],[1,0,1],[-1,0,1],[-1,0,-1],[1,0,-1]];
// dir(position, slot): unit vector of that sticker slot (from CORNER_FACELET/EDGE_FACELET order in cube.mjs)
const CDIR = [
  [[0,1,0],[1,0,0],[0,0,1]],   // URF: U9 R1 F3
  [[0,1,0],[0,0,1],[-1,0,0]],  // UFL: U7 F1 L3
  [[0,1,0],[-1,0,0],[0,0,-1]], // ULB: U1 L1 B3
  [[0,1,0],[0,0,-1],[1,0,0]],  // UBR: U3 B1 R3
  [[0,-1,0],[0,0,1],[1,0,0]],  // DFR: D3 F9 R7
  [[0,-1,0],[-1,0,0],[0,0,1]], // DLF: D1 L9 F7
  [[0,-1,0],[0,0,-1],[-1,0,0]],// DBL: D7 B9 L7
  [[0,-1,0],[1,0,0],[0,0,-1]], // DRB: D9 R9 B7
];
const EDIR = [
  [[0,1,0],[1,0,0]],   // UR
  [[0,1,0],[0,0,1]],   // UF
  [[0,1,0],[-1,0,0]],  // UL
  [[0,1,0],[0,0,-1]],  // UB
  [[0,-1,0],[1,0,0]],  // DR
  [[0,-1,0],[0,0,1]],  // DF
  [[0,-1,0],[-1,0,0]], // DL
  [[0,-1,0],[0,0,-1]], // DB
  [[0,0,1],[1,0,0]],   // FR
  [[0,0,1],[-1,0,0]],  // FL
  [[0,0,-1],[-1,0,0]], // BL
  [[0,0,-1],[1,0,0]],  // BR
];
const eq = (a,b)=>a[0]===b[0]&&a[1]===b[1]&&a[2]===b[2];
const matVec = (M,v)=>[M[0][0]*v[0]+M[0][1]*v[1]+M[0][2]*v[2], M[1][0]*v[0]+M[1][1]*v[1]+M[1][2]*v[2], M[2][0]*v[0]+M[2][1]*v[1]+M[2][2]*v[2]];
const matT = (M)=>[[M[0][0],M[1][0],M[2][0]],[M[0][1],M[1][1],M[2][1]],[M[0][2],M[1][2],M[2][2]]];

// All 24 proper rotation matrices (signed permutation matrices, det=+1)
function rotations() {
  const out = [];
  for (const px of [0,1,2]) for (const sx of [1,-1]) for (const py of [0,1,2]) { if (py===px) continue;
    for (const sy of [1,-1]) {
      const pz = 3-px-py;
      const ex=[0,0,0]; ex[px]=sx; const ey=[0,0,0]; ey[py]=sy;
      const ez=[ex[1]*ey[2]-ex[2]*ey[1], ex[2]*ey[0]-ex[0]*ey[2], ex[0]*ey[1]-ex[1]*ey[0]]; // z = x cross y, right-handed
      const M=[[ex[0],ey[0],ez[0]],[ex[1],ey[1],ez[1]],[ex[2],ey[2],ez[2]]];
      const det = M[0][0]*(M[1][1]*M[2][2]-M[1][2]*M[2][1]) - M[0][1]*(M[1][0]*M[2][2]-M[1][2]*M[2][0]) + M[0][2]*(M[1][0]*M[2][1]-M[1][1]*M[2][0]);
      if (det===1) out.push(M);
    }
  }
  return out;
}

// Build the Cube-object transform for rotation M: cp/ep = source position per target; co/eo = orientation delta.
function rotationCube(M) {
  const Mt = matT(M); // inverse
  const R = new Cube();
  for (let to=0; to<8; to++) {
    const src = CPOS.findIndex(p=>eq(matVec(Mt, CPOS[to]), p));
    R.cp[to] = src;
    const want = matVec(M, CDIR[src][0]); // image of source's slot-0 direction
    const n = CDIR[to].findIndex(d=>eq(d, want));
    if (n < 0) throw new Error('corner slot not found');
    R.co[to] = n; // cubie slot-0 sticker lands at position slot n (toFacelets: slot n -> position slot (n+co)%3)
  }
  for (let to=0; to<12; to++) {
    const src = EPOS.findIndex(p=>eq(matVec(Mt, EPOS[to]), p));
    R.ep[to] = src;
    const want = matVec(M, EDIR[src][0]);
    const n = EDIR[to].findIndex(d=>eq(d, want));
    if (n < 0) throw new Error('edge slot not found');
    R.eo[to] = n % 2; // (-n) mod 2 == n mod 2
  }
  return R;
}

const mul = (A, B) => new Cube(A).cornerMultiply(B).edgeMultiply(B); // A∘B: apply B, then A

export function invertState(S) {
  const inv = new Cube();
  for (let i=0;i<8;i++){ inv.cp[S.cp[i]]=i; inv.co[S.cp[i]]=(3-S.co[i])%3; }
  for (let i=0;i<12;i++){ inv.ep[S.ep[i]]=i; inv.eo[S.ep[i]]=(2-S.eo[i])%2; }
  return inv;
}

export const ROTS = rotations().map((M)=>{
  const R = rotationCube(M);
  const Rinv = invertState(R);
  // sigmainv[g]: face whose stickers land on face g = face with normal M^-1 * normal(g)
  const Mi = matT(M);
  const sigmainv = FN.map(n => FN.findIndex(m=>eq(matVec(Mi, n), m)));
  const sigma = Array(6);
  sigmainv.forEach((src, g) => { sigma[src] = g; });
  return { M, R, Rinv, sigmainv, sigma };
});

// conjugate: V = R ∘ C ∘ Rinv
export const conjugate = (C, rot) => mul(mul(rot.R, C), rot.Rinv);

// forward map C-frame -> V-frame: sigma(f) = M^-1 * normal(f) = sigmainv
export const fwdMap = (moves, rot) => moves.map(m => rot.sigmainv[(m/3)|0]*3 + (m%3));
// back-map a solution of the rotated view to a solution of C: the inverse permutation
export const backMap = (moves, rot) => moves.map(m => rot.sigma[(m/3)|0]*3 + (m%3));

export const FACES = 'URFDLB';
