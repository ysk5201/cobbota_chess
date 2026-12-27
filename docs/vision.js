// 2台の斜めカメラの画像から駒の位置を求める。画像の生の画素から直接答えを出すのではなく、特徴量(輪郭)に絞ってから計算する。
//   1. 盤のマス目の境目に合わせて、カメラの位置と向き、焦点距離、レンズのゆがみを求める(目印は使わない)
//      マス目の色を基準に、部屋の明かりとカメラの自動調整による色の違いも補正する
//   2. 駒の形とカメラの位置から、2枚の画像に写るはずの輪郭を計算する。手前の駒に隠れる所は除く
//   3. 盤の上で場所をずらしながら、2枚の輪郭が境目に最もよく重なる所を探す
// 人が指した手も、同じ輪郭の合わせ方で読み取る(Eyes.read)。
// 使うのは画像、駒の形、「どのマスに何があるか」(前の局面と読み取った手からわかる)だけ。駒の正確な位置は受け取らない。
import { SQ, TOP, squareXY, seat } from "./sim.js";
import { solve } from "./robot.js";

// 1920x1080のカメラ(C920相当、焦点距離1360画素)の画像から、盤の写る中央の960x720だけを使う。
// 盤の中心から800 mm、見下ろし50度。人の側の左前と右前
export const CAMERA = { width: 960, height: 720, focal: 1360, spots: [-1, 1].map(s => [s * 0.8 * Math.cos(50 * Math.PI / 180) * Math.SQRT1_2, -0.8 * Math.cos(50 * Math.PI / 180) * Math.SQRT1_2, 0.8 * Math.sin(50 * Math.PI / 180)]) };
const KIND = { k: "king", q: "queen", b: "bishop", n: "knight", r: "rook", p: "pawn" };
const REACH = 0.006;                                           // マスの中心からこの範囲を探す(m)
const SEEN = 13;                                               // 輪郭の明暗差がこれより小さければ「見つからない」とする。試した範囲では、空きマスは8以下、駒は18以上
const TILES = [[205, 137, 40], [33, 96, 73]];                   // 昼の明かりで写したときの、薄い色と濃い色のマスの色(仮)
const HELD = 25;                                               // 持っていれば駒が写るはずの所のうち、駒の色に変わった割合がこれ(%)を超えたら、つかめたとする
const BLOCK = 16, HAND = 6;                                    // 手を探す区画の大きさ(画素)と、手とみなす区画の数
const { width: W, height: H, focal: FOCAL } = CAMERA, MIDU = W / 2 - 0.5, MIDV = H / 2 - 0.5;

// ---- カメラの位置と向き ----
const norm = v => v.map(x => x / Math.hypot(...v));
const times = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
// 姿勢 {at: 位置, axes: 画像の右・下・奥の向き, zoom: 焦点距離の公称値に対する比, bend: レンズのゆがみ(樽形なら負)}
function aim(at, to) {
  const z = norm(to.map((v, i) => v - at[i])), x = norm(times(z, [0, 0, 1]));
  return { at, axes: [x, times(z, x), z], zoom: 1, bend: 0 };
}
const nudge = (pose, d) => {                                   // 位置をd[0..2]、向きをd[3..5]、zoomをd[6]、bendをd[7]だけ変える
  const w = d.slice(3, 6), turn = v => norm(times(w, v).map((x, i) => v[i] + x));
  const z = turn(pose.axes[2]), x0 = turn(pose.axes[0]), y = norm(times(z, x0));
  return { at: pose.at.map((v, i) => v + d[i]), axes: [times(y, z), y, z], zoom: pose.zoom + (d[6] ?? 0), bend: pose.bend + (d[7] ?? 0) };
};
const projector = ({ at, axes: [a, b, c], zoom, bend }) => (x, y, z) => {
  const p = x - at[0], q = y - at[1], r = z - at[2], far = c[0] * p + c[1] * q + c[2] * r;
  const u = (a[0] * p + a[1] * q + a[2] * r) / far, v = (b[0] * p + b[1] * q + b[2] * r) / far, k = FOCAL * zoom * (1 + bend * (u * u + v * v));
  return [MIDU + k * u, MIDV + k * v];
};

// マス目の境目の点。明るい側へ向かう向きを付ける
const EDGES = [];
for (let i = 0; i <= 8; i++)
  for (let j = 0; j < 8; j++)
    for (const k of [0.15, 0.38, 0.62, 0.85]) {
      const line = (i - 4) * SQ, along = (j + k - 4) * SQ, light = (i + j) % 2 === 1;   // a1は濃い色。境目の向こう側(i, j)が明るいか
      const sign = i === 8 ? ((7 + j) % 2 ? -1 : 1) : light ? 1 : -1;
      EDGES.push([line, along, sign, 0], [along, line, 0, sign]);
    }

function sampler(map) {
  return (u, v) => {
    const i = Math.floor(u), j = Math.floor(v);
    if (!(i >= 0 && j >= 0 && i < W - 1 && j < H - 1)) return 0;
    const f = u - i, g = v - j, k = j * W + i;
    return (map[k] * (1 - f) + map[k + 1] * f) * (1 - g) + (map[k + W] * (1 - f) + map[k + W + 1] * f) * g;
  };
}

// だいたいの姿勢guessから始め、マス目の境目が画像と重なる姿勢を求める。見つからなければnull
function locate(red, guess) {
  const lines = pose => {
    const project = projector(pose);
    return EDGES.map(([x, y, dx, dy]) => {
      const p = project(x, y, TOP), q = project(x + dx * 0.001, y + dy * 0.001, TOP), n = Math.hypot(q[0] - p[0], q[1] - p[1]);
      return [p[0], p[1], (q[0] - p[0]) / n, (q[1] - p[1]) / n];
    });
  };
  // まず、画像全体を上下左右にずらして大まかに合わせる
  let best = -1e9, shift = null;
  const first = lines(guess);
  for (let du = -48; du <= 48; du += 4)
    for (let dv = -48; dv <= 48; dv += 4) {
      let s = 0;
      for (const [u, v, nu, nv] of first) s += Math.max(-60, Math.min(60, red(u + du + nu * 7, v + dv + nv * 7) - red(u + du - nu * 7, v + dv - nv * 7)));
      if (s > best) { best = s; shift = [du, dv]; }
    }
  const [x, y] = guess.axes, w = [0, 1, 2].map(i => (y[i] * shift[0] / FOCAL - x[i] * shift[1] / FOCAL) * -1);
  let pose = nudge(guess, [0, 0, 0, ...w]), good = 0;
  // 次に、境目の点ごとに画像の境目までのずれを測り、ずれが小さくなるように位置と向きを直す。駒に隠れた点は大きく外れるので無視する
  for (const reach of [14, 12, 10, 8, 6, 5, 4, 3, 3, 3]) {
    const now = lines(pose), eps = 1e-4, P = [0, 1, 2, 3, 4, 5, 6, 7], moved = P.map(k => projector(nudge(pose, P.map(i => i === k ? eps : 0))));
    // 焦点距離とゆがみは、公称値から大きくは外れない(標準偏差1.5%と0.15)と見込んで求める
    const prior = [0, 0, 0, 0, 0, 0, (0.5 / 0.015) ** 2, (0.5 / 0.15) ** 2];
    const a = P.map(i => P.map(j => i === j ? 1e-6 + prior[i] : 0)), b = P.map(i => i === 6 ? prior[6] * (1 - pose.zoom) : i === 7 ? -prior[7] * pose.bend : 0);
    good = 0;
    now.forEach(([u, v, nu, nv], i) => {
      let top = 18, at = null;
      const g = t => red(u + nu * (t + 1.5), v + nv * (t + 1.5)) - red(u + nu * (t - 1.5), v + nv * (t - 1.5));
      for (let t = -reach; t <= reach; t += 0.5) { const d = g(t); if (d > top) { top = d; at = t; } }
      if (at === null || Math.abs(at) === reach) return;
      const l = g(at - 0.5), r = g(at + 0.5), curve = l - 2 * top + r;
      if (curve < 0) at += 0.25 * (l - r) / curve;             // 山の頂点を、刻みより細かく求める
      const weight = (1 - (at / (reach + 0.5)) ** 2) ** 2;
      if (Math.abs(at) < 1.5) good++;
      const [ex, ey] = EDGES[i], row = moved.map(f => { const p = f(ex, ey, TOP); return ((p[0] - u) * nu + (p[1] - v) * nv) / eps; });
      for (let m = 0; m < 8; m++) { b[m] += weight * row[m] * at; for (let n = 0; n < 8; n++) a[m][n] += weight * row[m] * row[n]; }
    });
    for (let m = 0; m < 8; m++) a[m][m] *= 1 + 1e-6;
    const d = solve(a, b);
    if (!d.every(Number.isFinite)) return null;
    pose = nudge(pose, d);
  }
  return good / EDGES.length > 0.35 ? { ...pose, project: projector(pose), good: good / EDGES.length } : null;
}

// 画像の色を、昼の明かりで写したときの色に直す倍率。盤のマスの色が基準になる
function balance(data, project) {
  const seen = [[], [], []];
  for (let i = 0; i < 8; i++)
    for (let j = 0; j < 8; j++)
      for (const [a, b] of [[0.2, 0.2], [0.8, 0.2], [0.2, 0.8], [0.8, 0.8], [0.5, 0.5]]) {
        const [u, v] = project((i + a - 4) * SQ, (j + b - 4) * SQ, TOP).map(Math.round), k = (v * W + u) * 4;
        if (u >= 0 && v >= 0 && u < W && v < H) for (let c = 0; c < 3; c++) seen[c].push(TILES[(i + j) % 2 ? 0 : 1][c] / Math.max(4, data[k + c]));
      }
  return seen.map(s => Math.max(0.4, Math.min(3, s.sort((a, b) => a - b)[s.length >> 1])));
}

// ---- 駒の輪郭 ----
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


// 駒が(x, y)に立っているとき、画像に写る輪切りの列
function ringsOf(project, slices, white, x, y) {
  const s = white === seat.white ? 1 : -1;                     // 人の駒は90度、ロボットの駒は-90度回して置いてある
  const rings = slices.map(({ z, ring }) => ring.map(([a, b]) => project(x - s * b, y + s * a, TOP + z)));
  const turn = Math.sign(rings[0].reduce((t, p, i, r) => t + cross([0, 0], p, r[(i + 1) % r.length]), 0));
  const boxes = rings.map(r => [Math.min(...r.map(p => p[0])), Math.min(...r.map(p => p[1])), Math.max(...r.map(p => p[0])), Math.max(...r.map(p => p[1]))]);
  return { rings, turn, boxes };
}
const inside = ({ rings, turn, boxes }, p, skip = -1) => rings.some((r, k) => {
  const b = boxes[k];
  return k !== skip && p[0] > b[0] && p[0] < b[2] && p[1] > b[1] && p[1] < b[3] && r.every((a, i) => cross(a, r[(i + 1) % r.length], p) * turn > 0.2);
});
// 輪郭の点と外向きの向き。othersは近くの駒。手前の駒に隠れる点と、同じ色の駒と重なって境目が出ない点は除く
function outline(shape, others) {
  const { rings, turn } = shape, out = [];
  rings.forEach((r, k) => r.forEach((a, i) => {
    const b = r[(i + 1) % r.length], p = [(a[0] + b[0]) / 2, (a[1] + b[1]) / 2], len = Math.hypot(b[0] - a[0], b[1] - a[1]);
    if (len < 0.3 || inside(shape, p, k)) return;
    const nu = turn * (b[1] - a[1]) / len, nv = -turn * (b[0] - a[0]) / len, near = [p[0] - nu * 2.5, p[1] - nv * 2.5], beyond = [p[0] + nu * 2.5, p[1] + nv * 2.5];
    if (others.some(o => (o.front && (inside(o, near) || inside(o, beyond))) || (o.same && inside(o, beyond)))) return;
    out.push([p[0], p[1], nu, nv]);
  }));
  return out;
}

export class Eyes {
  // shapes: 駒の種類 → slicesOf() の結果
  constructor(shapes) { this.shapes = shapes; }

  // 2枚の画像からカメラの姿勢を求める。盤が見えなければnull。imagesは {data(RGBA), width, height} を2つ
  open(images) {
    const views = images.map(({ data }, c) => {
      const n = W * H, red = new Uint8Array(n), light = new Uint8Array(n), dark = new Uint8Array(n);
      const count = new Uint32Array(256), level = f => { let s = 0, i = 0; while ((s += count[i]) < f * n) i++; return i; };
      for (let i = 0; i < n; i++) count[data[i * 4]]++;
      const low = level(0.05), wide = 165 / Math.max(20, level(0.95) - low);   // 明暗の幅をそろえてからマス目を探す
      for (let i = 0; i < n; i++) red[i] = Math.max(0, Math.min(255, (data[i * 4] - low) * wide + 30));
      const pose = locate(sampler(red), aim(CAMERA.spots[c], [0, 0, TOP]));
      if (!pose) return null;
      const gain = balance(data, pose.project);
      for (let i = 0, k = 0; i < n; i++, k += 4) {
        const r = Math.min(255, data[k] * gain[0]), g = Math.min(255, data[k + 1] * gain[1]), b = Math.min(255, data[k + 2] * gain[2]);
        light[i] = Math.min(r, g, b); dark[i] = Math.max(r, g, b);
      }
      return { gain, ...pose, light: sampler(light), dark: sampler(dark) };
    });
    if (views.some(v => !v)) return null;
    const shape = (view, p) => ringsOf(view.project, this.shapes[p.type], p.white, p.x, p.y);
    // 盤は色つき、駒は白と黒。白い駒は「赤緑青の一番小さい値」が盤より大きく、黒い駒は「一番大きい値」が盤より小さい
    const across = (view, white, a, b, c, d) => white ? view.light(a, b) - view.light(c, d)
      : view.dark(c, d) - view.dark(a, b) - Math.max(0, view.dark(a, b) - 75);
    // 駒pがマスにあるとしたらどこか。allは盤上の駒の一覧で、隠れる所を知るために使う
    const fit = (p, all) => {
      let [x, y] = squareXY(p.square), best = -1e9;
      const close = all.filter(o => o.square !== p.square).map(o => { const [a, b] = o.x === undefined ? squareXY(o.square) : [o.x, o.y]; return { ...o, x: a, y: b }; }).filter(o => Math.hypot(o.x - x, o.y - y) < 0.12);
      const around = views.map(v => close.map(o => ({ ...shape(v, o), same: o.white === p.white, front: Math.hypot(o.x - v.at[0], o.y - v.at[1]) < Math.hypot(x - v.at[0], y - v.at[1]) })));
      let count = 0;
      for (const [reach, step, gap] of [[REACH, 0.001, 2.5], [0.001, 0.00025, 1.7], [0.00025, 0.00005, 1.3]]) {
        // 点ごとに、盤の上で1 m動いたときに画像で動く量も持っておく
        const points = views.flatMap(v => {
          const o = v.project(x, y, TOP + 0.02), ex = v.project(x + 0.001, y, TOP + 0.02), ey = v.project(x, y + 0.001, TOP + 0.02);
          const j = [ex[0] - o[0], ey[0] - o[0], ex[1] - o[1], ey[1] - o[1]].map(d => d * 1e3);
          return outline(shape(v, { ...p, x, y }), around[views.indexOf(v)]).map(q => [v, j, ...q]);
        });
        count = points.length;
        best = -1e9;
        let move = [0, 0];
        const n = Math.round(reach / step);
        for (let i = -n; i <= n; i++)
          for (let k = -n; k <= n; k++) {
            const dx = i * step, dy = k * step;
            let s = 0;
            for (const [v, j, u0, v0, nu, nv] of points) {
              const u = u0 + j[0] * dx + j[1] * dy, w = v0 + j[2] * dx + j[3] * dy;
              s += Math.max(-45, Math.min(45, across(v, p.white, u - nu * gap, w - nv * gap, u + nu * gap, w + nv * gap)));   // 1点だけ強い境目に引かれないよう、上限を設ける
            }
            s /= Math.max(40, points.length);
            if (s > best) { best = s; move = [dx, dy]; }
          }
        x += move[0]; y += move[1];
      }
      return { x, y, score: best, ok: best > SEEN, points: count };
    };
    return { views, fit, shape };
  }

  // 何がどのマスにあるかわかっている駒の、正確な位置を求める。1回目の結果で隠れ方を計算し直し、もう一度合わせる
  look(images, pieces) {
    const start = performance.now(), eyes = this.open(images);
    if (!eyes) return null;
    let found = pieces.map(p => ({ ...p, ...eyes.fit(p, pieces) }));
    found = pieces.map(p => ({ ...p, ...eyes.fit(p, found) }));
    this.views = eyes.views;
    if (found.every(f => f.ok)) this.clean = { images, views: eyes.views };
    return { found, views: eyes.views, shape: eyes.shape, ms: performance.now() - start };
  }

  // 手が写っていない画像を覚えておく。lookは、すべての駒が見えたときに自分で覚える
  remember(images) {
    const eyes = this.open(images);
    this.clean = eyes && { images, views: eyes.views };
  }

  // 覚えた画像と比べて、盤の上とその手前に、駒以外の物(人の手など)があるかを調べる。squaresは駒が動いたはずのマスで、ここは変わっていてよい。
  // 影は明るさだけを変えるので、色味の変化を見る
  strange(images, views, squares) {
    if (!this.clean) return 0;
    return Math.max(...views.map((view, c) => {
      const skip = squares.map(s => {
        const [x, y] = squareXY(s), p = [-1, 1].flatMap(a => [-1, 1].flatMap(b => [0, 0.065].map(z => view.project(x + a * SQ / 2, y + b * SQ / 2, z))));
        return [Math.min(...p.map(q => q[0])) - 6, Math.min(...p.map(q => q[1])) - 6, Math.max(...p.map(q => q[0])) + 6, Math.max(...p.map(q => q[1])) + 6];
      });
      const zone = [[-0.15, -0.15], [0.15, -0.15], [0.15, 0.13], [-0.15, 0.13]].map(([x, y]) => view.project(x, y, 0)), old = this.clean.views[c].gain;
      const turn = Math.sign(cross(zone[0], zone[1], zone[2]));
      let n = 0;
      for (let v = 0; v + BLOCK <= H; v += BLOCK)
        for (let u = 0; u + BLOCK <= W; u += BLOCK) {
          const mid = [u + BLOCK / 2, v + BLOCK / 2];
          if (!zone.every((p, i) => cross(p, zone[(i + 1) % 4], mid) * turn > 0) || skip.some(b => u + BLOCK > b[0] && u < b[2] && v + BLOCK > b[1] && v < b[3])) continue;
          const now = [0, 0, 0], was = [0, 0, 0];
          for (let j = v; j < v + BLOCK; j += 2)
            for (let i = u; i < u + BLOCK; i += 2)
              for (let k = 0; k < 3; k++) { const at = (j * W + i) * 4 + k; now[k] += images[c].data[at] * view.gain[k] / 64; was[k] += this.clean.images[c].data[at] * old[k] / 64; }
          const a = now[0] + now[1] + now[2] + 30, b = was[0] + was[1] + was[2] + 30;
          if (now.reduce((t, x, k) => t + Math.abs(x / a - was[k] / b), 0) > 0.12 || a > 2.5 * b) n++;
        }
      return n;
    }));
  }

  // 人が指した手を読み取る。gameは指す前の対局(chess.js)。
  // 指せる手ごとに、指した後の盤が画像とどれだけ合うかを点数にし、最も合う手を選ぶ。「まだ指していない」も候補に入れる
  read(images, game) {
    const start = performance.now(), eyes = this.open(images);
    if (!eyes) return { san: null, why: "盤のマス目が見えません", likely: [] };
    const now = () => Object.fromEntries(game.board().flat().filter(Boolean).map(c => [c.square, { type: KIND[c.type], white: c.color === "w", square: c.square }]));
    const before = now(), options = [{ san: null, board: before }];
    for (const san of game.moves()) { game.move(san); options.push({ san, board: now() }); game.undo(); }
    const name = p => p ? p.type + p.white : "";
    const squares = new Set(options.flatMap(o => [...new Set([...Object.keys(o.board), ...Object.keys(before)])].filter(s => name(o.board[s]) !== name(before[s]))));
    const all = Object.values(before), totals = options.map(() => 0);
    for (const s of squares) {
      const scores = {};                                       // このマスにありうる駒ごとの、輪郭の合い具合
      for (const o of options) if (o.board[s]) scores[name(o.board[s])] ??= eyes.fit(o.board[s], all).score;
      const most = Math.max(...Object.values(scores));
      options.forEach((o, i) => { totals[i] += o.board[s] ? scores[name(o.board[s])] - SEEN : SEEN - most; });
    }
    const order = totals.map((t, i) => i).sort((a, b) => totals[b] - totals[a]), [first, second] = order;
    const best = options[first], margin = totals[first] - (totals[second] ?? -99), board = Object.values(best.board);
    // 選んだ手のとおりなら、盤上のすべての駒が見つかるはず。違えば、反則の手か、手や物が写り込んでいる
    const missing = board.filter(p => !eyes.fit(p, board).ok).map(p => p.square);
    // 取った手なら、そのマスには前にいた駒より新しい駒の方がよく合うはず
    const stays = board.filter(p => before[p.square] && name(before[p.square]) !== name(p) && eyes.fit(before[p.square], board).score > eyes.fit(p, board).score - 5).map(p => p.square);
    const moved = [...squares].filter(s => name(best.board[s]) !== name(before[s])), strange = this.strange(images, eyes.views, moved), hand = strange >= HAND;
    const why = hand ? "盤の上に手か物があります" : stays.length ? `${stays.join("、")}の駒が取られずに残っています` : missing.length ? `${missing.join("、")}の駒が見つかりません` : margin < 8 ? "2つの手の見分けがつきません" : best.san ? "" : "まだ指していません";
    return { san: why ? null : best.san, why, hand, strange, margin, likely: order.map(i => options[i].san).filter(Boolean), options: options.length - 1, ms: performance.now() - start };
  }

  // つかむ前(before)と持ち上げた後(after)の画像を比べ、持っていれば駒が写るはずの所が、駒の色に変わったかを調べる。
  // tipは関節の角度からわかる指先の位置。pieceは {type, white, grasp: 駒の底から指先までの高さ}
  held(before, after, tip, piece) {
    if (!this.views) return { held: false, change: [0, 0], boxes: [] };
    const change = [], boxes = [], { white, grasp } = piece;
    let hits = 0, all = 0;
    // 駒の色か。駒は、影になっても盤や紙ほど色味がつかない
    const own = c => { const most = Math.max(...c), least = Math.min(...c); return white ? least > 58 && most - least < 0.45 * most : most < 95 && most - least < 0.35 * most + 8; };
    this.views.forEach((view, c) => {
      const lift = tip[2] - grasp - TOP, shape = ringsOf((x, y, z) => view.project(x, y, z + lift), this.shapes[piece.type], white, tip[0], tip[1]);
      // 斜め上から見るので、指先の角が下にはみ出して写る。それより下の、駒の輪郭の内側だけを見る
      const edge = [0, 1, 2, 3].map(k => (k < 2 ? Math.min : Math.max)(...shape.boxes.map(b => b[k])));
      const box = [edge[0], Math.max(edge[1], view.project(tip[0], tip[1], tip[2] - 0.0125)[1]), edge[2], edge[3]].map(Math.round);
      let n = 0, hit = 0;
      for (let v = box[1]; v <= box[3]; v++)
        for (let u = box[0]; u <= box[2]; u++) {
          if (!inside(shape, [u, v])) continue;
          const i = (v * W + u) * 4, of = image => view.gain.map((g, k) => image.data[i + k] * g), a = of(before[c]), b = of(after[c]), diff = Math.abs(a[0] - b[0]) + Math.abs(a[1] - b[1]) + Math.abs(a[2] - b[2]);
          if (own(a)) continue;                                // 前から駒の色だった所(後ろにある同じ色の駒など)では、判断できない
          n++;
          if (diff > 60 && own(b)) hit++;                      // 指の影が動いただけでも画像は変わるので、変わったうえに駒の色になった画素だけを数える
        }
      change.push(100 * hit / Math.max(1, n)); hits += hit; all += n;
      boxes.push(box);
    });
    const share = 100 * hits / Math.max(1, all);
    return { held: share > HELD, share, change, boxes };
  }
}
