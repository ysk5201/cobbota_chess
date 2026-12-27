// 上カメラの画像から駒の位置を求める。画像の生の画素から直接答えを出すのではなく、特徴量(輪郭)に絞ってから計算する。
//   1. 盤の四隅の緑の印を見つけ、カメラの位置と向きを求める
//   2. 駒の形とカメラの位置から、画像に写るはずの輪郭を計算する
//   3. 輪郭をずらしながら、明暗の境目に最もよく重なる位置を探す
// 人が指した手も、同じ輪郭の合わせ方で読み取る(Eye.read)。
// 使うのは画像、駒の形、「どのマスに何があるか」(前の局面と読み取った手からわかる)だけ。駒の正確な位置は受け取らない。
import { SQ, TOP, squareXY } from "./sim.js";

export const CAMERA = { size: 1080, fov: 30, height: 0.62 };   // 画像の一辺(画素)、画角(度)、机からの高さ(m)
export const MARKS = [[-0.0955, 0.0945], [0.0955, 0.0945], [-0.0955, -0.0945], [0.0955, -0.0945]];
const FOCAL = CAMERA.size / 2 / Math.tan(CAMERA.fov * Math.PI / 360), MID = CAMERA.size / 2 - 0.5;
const KIND = { k: "king", q: "queen", b: "bishop", n: "knight", r: "rook", p: "pawn" };
const REACH = 0.0045;                                          // マスの中心からこの範囲を探す(m)
const SEEN = 28;                                               // 輪郭の明暗差がこれより小さければ「見つからない」とする。試した範囲では、空きマスは24以下、駒は31以上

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

  // 画像からカメラの姿勢を求め、「駒pがマスにあるとしたらどこか」を調べる関数fitを返す。印が見えなければnull
  // image: {data(RGBA), width, height}、p: {type, white, square}
  open(image) {
    const marks = findMarks(image);
    if (!marks) return null;
    const project = calibrate(marks), { data, width, height } = image;
    const fit = p => {
      const pick = (u, v, c) => {
        const i = Math.floor(u), j = Math.floor(v);
        if (i < 0 || j < 0 || i >= width - 1 || j >= height - 1) return 0;
        const f = u - i, g = v - j, k = (j * width + i) * 4 + c, w = width * 4;
        return (data[k] * (1 - f) + data[k + 4] * f) * (1 - g) + (data[k + w] * (1 - f) + data[k + w + 4] * f) * g;
      };
      const red = (u, v) => pick(u, v, 0), blue = (u, v) => pick(u, v, 2), tint = (u, v) => 300 * blue(u, v) / Math.max(70, red(u, v));
      // 輪郭をまたぐ明暗差。黒い駒は明るさ(赤の成分)を見る。白い駒の陰と間違えないよう、内側が暗くなければ点を引く。
      // 白い駒は薄い色のマスと明るさが近いので、色味(青と赤の比)も見る。影の中では色味の差が消えるが、明るさの差が出るので、大きい方を使う
      const across = p.white
        ? (a, b, c, d) => Math.max(tint(a, b) - tint(c, d), (blue(a, b) - blue(c, d)) * 0.6)
        : (a, b, c, d) => red(c, d) - red(a, b) - Math.max(0, red(a, b) - 80);
      // 輪郭全体の平均。1点だけ強い境目に引かれないよう、差には上限を設ける
      const score = (points, du, dv, gap) => {
        let s = 0;
        for (const [u, v, nu, nv] of points) {
          const d = across(u + du - nu * gap, v + dv - nv * gap, u + du + nu * gap, v + dv + nv * gap);
          s += Math.max(-45, Math.min(45, d));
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
    };
    return { marks, fit };
  }

  // 何がどのマスにあるかわかっている駒の、正確な位置を求める
  look(image, pieces) {
    const start = performance.now(), view = this.open(image);
    return view && { found: pieces.map(view.fit), marks: view.marks, ms: performance.now() - start };
  }

  // 人が指した手を読み取る。gameは指す前の対局(chess.js)。
  // 指せる手ごとに、指した後の盤が画像とどれだけ合うかを点数にし、最も合う手を選ぶ。「まだ指していない」も候補に入れる
  read(image, game) {
    const start = performance.now(), view = this.open(image);
    if (!view) return { why: "四隅の印が見えません" };
    const now = () => Object.fromEntries(game.board().flat().filter(Boolean).map(c => [c.square, { type: KIND[c.type], white: c.color === "w", square: c.square }]));
    const before = now(), options = [{ san: null, board: before }];
    for (const san of game.moves()) { game.move(san); options.push({ san, board: now() }); game.undo(); }
    const name = p => p ? p.type + p.white : "";
    const squares = new Set(options.flatMap(o => [...new Set([...Object.keys(o.board), ...Object.keys(before)])].filter(s => name(o.board[s]) !== name(before[s]))));
    const totals = options.map(() => 0);
    for (const s of squares) {
      const scores = { };                                      // このマスにありうる駒ごとの、輪郭の合い具合
      for (const o of options) if (o.board[s]) scores[name(o.board[s])] ??= view.fit(o.board[s]).score;
      const most = Math.max(...Object.values(scores));
      options.forEach((o, i) => { totals[i] += o.board[s] ? scores[name(o.board[s])] - SEEN : SEEN - most; });
    }
    const order = totals.map((t, i) => i).sort((a, b) => totals[b] - totals[a]), [first, second] = order;
    const best = options[first], margin = totals[first] - (totals[second] ?? -99);
    // 選んだ手のとおりなら、盤上のすべての駒が見つかるはず。違えば、反則の手か、手や物が写り込んでいる
    const missing = Object.values(best.board).filter(p => !view.fit(p).ok).map(p => p.square);
    // 取った手なら、そのマスには前にいた駒より新しい駒の方がよく合うはず
    const stays = Object.values(best.board).filter(p => before[p.square] && name(before[p.square]) !== name(p) && view.fit(before[p.square]).score > view.fit(p).score - 5).map(p => p.square);
    const why = stays.length ? `${stays.join("、")}の駒が取られずに残っています` : missing.length ? `${missing.join("、")}の駒が見つかりません` : margin < 8 ? "2つの手の見分けがつきません" : best.san ? "" : "まだ指していません";
    return { san: why ? null : best.san, why, margin, options: options.length - 1, ms: performance.now() - start };
  }
}

// 横カメラ。盤の横から、持ち上げた手の高さを水平に見る。背の高い駒も、持ち上げた駒の下には届かない
export const SIDE = { width: 640, height: 480, fov: 36, from: [-0.47, 0.03, 0.088], to: [0, 0.03, 0.088] };

// つかむ前(before)と持ち上げた後(after)の画像を比べ、指先のすぐ下に駒が現れたかを調べる。tipは関節の角度からわかる指先の位置
export function checkHeld(before, after, tip) {
  const { width, height, fov, from } = SIDE, far = tip[0] - from[0], scale = height / 2 / Math.tan(fov * Math.PI / 360) / far;   // 画素/m
  const u = width / 2 + (from[1] - tip[1]) * scale, guess = height / 2 + (from[2] - tip[2]) * scale, { data } = after;
  // 指はオレンジ色。その下端を探し、カメラの取り付けの狂いを補正する
  let low = -1;
  for (let v = Math.round(guess - 25); v <= guess + 15; v++) {
    let n = 0;
    for (let c = Math.round(u - 20); c <= u + 20; c++) {
      const i = (v * width + c) * 4;
      if (data[i] > 60 && data[i] > 1.7 * data[i + 1] && data[i] > 1.7 * data[i + 2]) n++;
    }
    if (n >= 3) low = v;
  }
  if (low < 0) return { held: false, why: "指が見えません" };
  const box = [u - 0.005 * scale, low + 0.002 * scale, u + 0.005 * scale, low + 0.008 * scale].map(Math.round);
  const sum = [0, 0, 0];
  let n = 0;
  for (let v = box[1]; v <= box[3]; v++)
    for (let c = box[0]; c <= box[2]; c++, n++)
      for (let k = 0; k < 3; k++) sum[k] += data[(v * width + c) * 4 + k] - before.data[(v * width + c) * 4 + k];
  const change = sum.reduce((t, s) => t + Math.abs(s / n), 0);  // ノイズは平均で消え、駒があれば大きく変わる
  return { held: change > 15, change, box };
}
