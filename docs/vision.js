// 上カメラの画像から駒の位置を求める。画像の生の画素から直接答えを出すのではなく、特徴量(輪郭)に絞ってから計算する。
//   1. 盤の四隅の緑の印を見つけ、カメラの位置と向きを求める
//   2. 駒の形とカメラの位置から、画像に写るはずの輪郭を計算する
//   3. 輪郭をずらしながら、明暗の境目に最もよく重なる位置を探す
// 使うのは画像、駒の形、「どのマスに何があるか」(指し手からわかる)だけ。駒の正確な位置は受け取らない。
import { SQ, TOP, squareXY } from "./sim.js";

export const CAMERA = { size: 1080, fov: 30, height: 0.62 };   // 画像の一辺(画素)、画角(度)、机からの高さ(m)
export const MARKS = [[-0.0955, 0.0945], [0.0955, 0.0945], [-0.0955, -0.0945], [0.0955, -0.0945]];
const FOCAL = CAMERA.size / 2 / Math.tan(CAMERA.fov * Math.PI / 360), MID = CAMERA.size / 2 - 0.5;
const REACH = 0.0045;                                          // マスの中心からこの範囲を探す(m)
const SEEN = 20;                                               // 輪郭の明暗差がこれより小さければ「見つからない」とする

// 緑の画素を画像の四分割ごとに集める。中央値のまわりだけで重心をとり、離れた所に紛れた画素を除く
function findMarks({ data, width, height }) {
  const green = [0, 1, 2, 3].map(() => []);
  for (let v = 0; v < height; v++)
    for (let u = 0; u < width; u++) {
      const i = (v * width + u) * 4;
      if (data[i + 1] > 35 && data[i + 1] > 1.25 * Math.max(data[i], data[i + 2])) green[(v > height / 2 ? 2 : 0) + (u > width / 2 ? 1 : 0)].push([u, v]);
    }
  if (green.some(g => g.length < 300)) return null;
  return green.map(g => {
    const mid = k => g.map(p => p[k]).sort((a, b) => a - b)[g.length >> 1], mean = (l, k) => l.reduce((t, p) => t + p[k], 0) / l.length;
    let c = [mid(0), mid(1)];
    for (let i = 0; i < 3; i++) {
      const near = g.filter(p => Math.hypot(p[0] - c[0], p[1] - c[1]) < 20);
      c = [mean(near, 0), mean(near, 1)];
    }
    return c;
  });
}

function solve(a, b) {
  const n = b.length;
  for (let i = 0; i < n; i++) {
    let p = i;
    for (let r = i + 1; r < n; r++) if (Math.abs(a[r][i]) > Math.abs(a[p][i])) p = r;
    [a[i], a[p]] = [a[p], a[i]]; [b[i], b[p]] = [b[p], b[i]];
    for (let r = i + 1; r < n; r++) {
      const k = a[r][i] / a[i][i];
      for (let c = i; c < n; c++) a[r][c] -= k * a[i][c];
      b[r] -= k * b[i];
    }
  }
  for (let i = n - 1; i >= 0; i--) {
    for (let c = i + 1; c < n; c++) b[i] -= a[i][c] * b[c];
    b[i] /= a[i][i];
  }
  return b;
}

// 四隅の印の画像上の位置から射影変換を求め、カメラの姿勢に分解する。返すのは「盤のmm座標(x,y,z)→画素」の関数
function calibrate(marks) {
  const a = [], b = [];
  marks.forEach(([u, v], i) => {
    const [x, y] = MARKS[i], p = (u - MID) / FOCAL, q = (v - MID) / FOCAL;
    a.push([x, y, 1, 0, 0, 0, -p * x, -p * y], [0, 0, 0, x, y, 1, -q * x, -q * y]);
    b.push(p, q);
  });
  const h = [...solve(a, b), 1], col = i => [h[i], h[i + 3], h[i + 6]];
  const scale = 2 / (Math.hypot(...col(0)) + Math.hypot(...col(1)));
  const [r1, r2, t] = [0, 1, 2].map(i => col(i).map(v => v * scale));
  const r3 = [r1[1] * r2[2] - r1[2] * r2[1], r1[2] * r2[0] - r1[0] * r2[2], r1[0] * r2[1] - r1[1] * r2[0]];
  return (x, y, z) => {
    const [p, q, d] = [0, 1, 2].map(i => r1[i] * x + r2[i] * y + r3[i] * (z - TOP) + t[i]);
    return [MID + FOCAL * p / d, MID + FOCAL * q / d];
  };
}

const cross = (o, a, b) => (a[0] - o[0]) * (b[1] - o[1]) - (a[1] - o[1]) * (b[0] - o[0]);
function hull(points) {
  points.sort((a, b) => a[0] - b[0] || a[1] - b[1]);
  const half = list => {
    const out = [];
    for (const p of list) {
      while (out.length > 1 && cross(out[out.length - 2], out[out.length - 1], p) <= 0) out.pop();
      out.push(p);
    }
    out.pop();
    return out;
  };
  return [...half(points), ...half([...points].reverse())];
}

// 駒を水平に輪切りにした形。輪郭の計算に使う
export function slicesOf(vertices, stride) {
  let top = 0;
  for (let i = 2; i < vertices.length; i += stride) top = Math.max(top, vertices[i]);
  const levels = 18, out = [];
  for (let k = 0; k < levels; k++) {
    const z = 0.0004 + (top - 0.0008) * k / (levels - 1), cut = [];
    for (let i = 0; i < vertices.length; i += stride * 3)
      for (let e = 0; e < 3; e++) {
        const a = i + e * stride, b = i + (e + 1) % 3 * stride, za = vertices[a + 2] - z, zb = vertices[b + 2] - z;
        if (za * zb > 0 || za === zb) continue;
        const f = za / (za - zb);
        cut.push([vertices[a] + f * (vertices[b] - vertices[a]), vertices[a + 1] + f * (vertices[b + 1] - vertices[a + 1])]);
      }
    if (cut.length < 3) continue;
    const h = hull(cut), ring = [];                            // 角の数によらず、ほぼ等間隔の点にする
    const lens = h.map((p, i) => Math.hypot(h[(i + 1) % h.length][0] - p[0], h[(i + 1) % h.length][1] - p[1])), all = lens.reduce((x, y) => x + y, 0);
    for (let i = 0, j = 0, past = 0; i < 28; i++) {
      const want = all * i / 28;
      while (past + lens[j] < want) past += lens[j++];
      const f = (want - past) / lens[j], p = h[j], q = h[(j + 1) % h.length];
      ring.push([p[0] + f * (q[0] - p[0]), p[1] + f * (q[1] - p[1])]);
    }
    out.push({ z, ring });
  }
  return out;
}

// 駒が(x, y)に立っているとき、画像に写る輪郭の点と外向きの向き
function outline(project, slices, white, x, y) {
  const s = white ? 1 : -1;                                    // 白は90度、黒は-90度回して置いてある
  const rings = slices.map(({ z, ring }) => ring.map(([a, b]) => project(x - s * b, y + s * a, TOP + z)));
  const turn = Math.sign(rings[0].reduce((t, p, i, r) => t + cross([0, 0], p, r[(i + 1) % r.length]), 0));
  const inside = (r, p) => r.every((a, i) => cross(a, r[(i + 1) % r.length], p) * turn > 0.2);
  const out = [];
  rings.forEach((r, k) => r.forEach((a, i) => {
    const b = r[(i + 1) % r.length], p = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (len < 0.3 || rings.some((o, j) => j !== k && inside(o, p))) return;
    out.push([p[0], p[1], turn * (b[1] - a[1]) / len, -turn * (b[0] - a[0]) / len]);
  }));
  return out;
}

export class Eye {
  // shapes: 駒の種類 → slicesOf() の結果
  constructor(shapes) { this.shapes = shapes; }

  // image: {data(RGBA), width, height}、pieces: [{type, white, square}]
  look(image, pieces) {
    const start = performance.now(), marks = findMarks(image);
    if (!marks) return null;
    const project = calibrate(marks), { data, width, height } = image;
    const found = pieces.map(p => {
      const pick = (u, v, c) => {
        const i = Math.floor(u), j = Math.floor(v);
        if (i < 0 || j < 0 || i >= width - 1 || j >= height - 1) return 0;
        const f = u - i, g = v - j, k = (j * width + i) * 4 + c, w = width * 4;
        return (data[k] * (1 - f) + data[k + 4] * f) * (1 - g) + (data[k + w] * (1 - f) + data[k + w + 4] * f) * g;
      };
      // 黒い駒は明るさ(赤の成分)、白い駒は色味(青と赤の比)を見る。白い駒と薄い色のマスは明るさがほぼ同じで、影でも変わるため
      const at = p.white ? (u, v) => 300 * pick(u, v, 2) / Math.max(20, pick(u, v, 0)) : (u, v) => pick(u, v, 0);
      const sign = p.white ? 1 : -1;
      // 輪郭の内と外の明暗差の平均。1点だけ強い境目に引かれないよう、差には上限を設ける
      const score = (points, du, dv, gap) => {
        let s = 0;
        for (const [u, v, nu, nv] of points) {
          const d = sign * (at(u + du - nu * gap, v + dv - nv * gap) - at(u + du + nu * gap, v + dv + nv * gap));
          s += Math.max(-15, Math.min(45, d));
        }
        return s / points.length;
      };
      let [x, y] = squareXY(p.square), best = -1e9;
      const px = Math.hypot(project(x + 0.01, y, TOP)[0] - project(x, y, TOP)[0], project(x + 0.01, y, TOP)[1] - project(x, y, TOP)[1]) / 0.01;
      for (const [reach, step, gap] of [[REACH * px, 2, 2.5], [2.4, 0.6, 1.5], [0.6, 0.15, 1.2]]) {
        const points = outline(project, this.shapes[p.type], p.white, x, y);
        let move = [0, 0];
        best = -1e9;
        for (let du = -reach; du <= reach + 1e-6; du += step)
          for (let dv = -reach; dv <= reach + 1e-6; dv += step) {
            const s = score(points, du, dv, gap);
            if (s > best) { best = s; move = [du, dv]; }
          }
        // 画素のずれを盤上の長さに直す
        const o = project(x, y, TOP), ex = project(x + 0.001, y, TOP), ey = project(x, y + 0.001, TOP);
        const [a, b, c, d] = [ex[0] - o[0], ey[0] - o[0], ex[1] - o[1], ey[1] - o[1]], det = a * d - b * c;
        x += (d * move[0] - b * move[1]) / det / 1000;
        y += (a * move[1] - c * move[0]) / det / 1000;
      }
      return { x, y, score: best, ok: best > SEEN, outline: outline(project, this.shapes[p.type], p.white, x, y), centre: project(x, y, TOP) };
    });
    return { found, marks, ms: performance.now() - start };
  }
}
