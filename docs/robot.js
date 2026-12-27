// COBOTTAの逆運動学と軌道。
// ロボット座標: 原点はJ1軸の足元、xは盤の奥(人の側)へ、yは左右、zは上。長さはm、角度はrad。
// 手の姿勢は tilt と spin で表す。tilt=0は真下向き、正なら指先を奥へ、負なら手前へ傾ける。
// 指はいつも左右(y)から水平にはさむので、傾けても両方の指が同じ高さで当たる。spinは指の軸まわりの回転。
const TAU = 2 * Math.PI, RAD = Math.PI / 180;
const wrap = a => ((a + Math.PI) % TAU + TAU) % TAU - Math.PI;
const cross = (a, b) => [a[1] * b[2] - a[2] * b[1], a[2] * b[0] - a[0] * b[2], a[0] * b[1] - a[1] * b[0]];
const col = (r, i) => [r[i], r[i + 3], r[i + 6]];
const mul = (a, b) => [0, 1, 2].flatMap(i => [0, 1, 2].map(j => a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j]));
const apply = (r, v) => [0, 1, 2].map(i => r[3 * i] * v[0] + r[3 * i + 1] * v[1] + r[3 * i + 2] * v[2]);
const turnY = a => [Math.cos(a), 0, Math.sin(a), 0, 1, 0, -Math.sin(a), 0, Math.cos(a)];
const turnZ = a => [Math.cos(a), -Math.sin(a), 0, Math.sin(a), Math.cos(a), 0, 0, 0, 1];
const facing = (tilt, spin) => mul(mul(turnY(-tilt), [-1, 0, 0, 0, 1, 0, 0, 0, -1]), turnZ(spin));

export function solve(a, b) {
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

export class Arm {
  constructor(model) {
    this.k = model.ik;
    this.joints = model.joints;
  }

  // 可動端までの余裕(rad)。負なら範囲外
  margin(q) {
    return Math.min(...q.map((v, i) => Math.min(v - this.joints[i].lower, this.joints[i].upper - v)));
  }

  // 関節角から、指先の位置と手の向き、各関節の軸を求める
  forward(q) {
    let r = [1, 0, 0, 0, 1, 0, 0, 0, 1], p = [0, 0, 0];
    const axes = this.joints.map((j, i) => {
      p = apply(r, j.pos).map((v, k) => v + p[k]);
      const [x, y, z] = j.axis, axis = apply(r, j.axis), c = Math.cos(q[i]), s = Math.sin(q[i]);
      r = mul(r, z ? turnZ(q[i]) : y ? turnY(q[i]) : [1, 0, 0, 0, c, -s, 0, s, c]);
      return { axis, at: p };
    });
    return { r, p: apply(r, [0, 0, this.k.tip]).map((v, k) => v + p[k]), axes };
  }

  // 真下向き、または腕の面の中で傾けたときの式による解。下のikの出発点に使う
  start([x, y, z], tilt) {
    const k = this.k, r = Math.hypot(x, y), len = k.tip + k.wrist_len;
    if (r <= k.wrist_side) return null;
    const lean = tilt * x / r, rho = Math.sqrt(r * r - k.wrist_side ** 2) - len * Math.sin(lean), w = z + len * Math.cos(lean) - k.shoulder_z;
    const c = Math.max(-1, Math.min(1, (rho * rho + w * w - k.upper_arm ** 2 - k.forearm ** 2) / (2 * k.upper_arm * k.forearm)));
    const b = Math.acos(c), q1 = Math.atan2(y, x) + Math.asin(k.wrist_side / r);
    const q2 = Math.atan2(rho, w) - Math.atan2(k.forearm * Math.sin(b), k.upper_arm + k.forearm * c), q3 = b + k.elbow_skew;
    return [wrap(q1), wrap(q2), wrap(q3), 0, wrap(Math.PI - q2 - q3 - lean), wrap(q1)];
  }

  // 指先をp、手の向きを(tilt, spin)にする関節角。nearから少しずつ直して求める。届かなければnull
  ik(p, tilt = 0, spin = 0, near = null) {
    let q = near ?? this.start(p, tilt);
    if (!q) return null;
    if (!near) q[5] = wrap(q[5] - spin);
    const want = facing(tilt, spin);
    for (let n = 0; n < 40; n++) {
      const now = this.forward(q), e = p.map((v, i) => v - now.p[i]);
      const w = [0, 1, 2].map(i => cross(col(now.r, i), col(want, i))).reduce((a, b) => a.map((v, i) => v + b[i] / 2), [0, 0, 0]);
      if (Math.hypot(...e) < 1e-7 && Math.hypot(...w) < 1e-6) {
        const flipped = col(now.r, 2).reduce((t, v, i) => t + v * want[3 * i + 2], 0) < 0;
        return !flipped && this.margin(q) > 0 ? q : null;
      }
      // 位置と向きのずれを、関節の速さの関係(ヤコビ行列)から角度の直しに換える
      const jac = now.axes.map(({ axis, at }) => [...cross(axis, now.p.map((v, i) => v - at[i])), ...axis.map(v => v * 0.1)]);
      const d = [...e, ...w.map(v => v * 0.1)];
      const a = jac.map((r, i) => jac.map((c, j) => r.reduce((t, v, k) => t + v * c[k], 0) + (i === j ? 1e-8 : 0)));
      const step = solve(a, jac.map(r => r.reduce((t, v, k) => t + v * d[k], 0))), most = Math.max(...step.map(Math.abs));
      if (!(most < 1e3)) return null;
      q = q.map((v, i) => v + step[i] * Math.min(1, 0.3 / most));
    }
    return null;
  }

  // 直線に沿って動く軌道。from/toは {p, tilt, spin}、q0は今の関節角。最高速度のspeed倍を超えない、滑らかな加減速にする
  line(from, to, speed, q0) {
    const dist = Math.hypot(...to.p.map((v, i) => v - from.p[i]));
    const n = Math.max(2, Math.ceil(dist / 0.004), Math.ceil(Math.abs(to.tilt - from.tilt) / 0.05), Math.ceil(Math.abs(to.spin - from.spin) / 0.05));
    const mix = (a, b, u) => a + (b - a) * u, qs = [q0], s = [0];
    for (let i = 1; i <= n; i++) {
      const u = i / n, old = qs[i - 1], q = this.ik(from.p.map((v, j) => mix(v, to.p[j], u)), mix(from.tilt, to.tilt, u), mix(from.spin, to.spin, u), old);
      if (!q || q.some((v, j) => Math.abs(v - old[j]) > 0.35)) throw new Error("届かない位置を通ります");
      qs.push(q);
      s.push(s[i - 1] + Math.max(1e-6, ...q.map((v, j) => Math.abs(v - old[j]) / this.joints[j].vmax)));
    }
    const total = s[n], time = Math.max(1.5 * total / speed, 0.25);
    return {
      time, end: qs[n],
      at(t) {
        const v = Math.min(1, t / time), goal = (3 * v * v - 2 * v ** 3) * total;
        let lo = 0, hi = n;
        while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (s[mid] <= goal) lo = mid; else hi = mid; }
        const f = Math.min(1, (goal - s[lo]) / (s[hi] - s[lo]));
        return qs[lo].map((a, j) => a + (qs[hi][j] - a) * f);
      }
    };
  }
}

export const TILTS = [0, -4, 4, -8, 8, -12, 12, -16, 16, -20, 20, -24, 24].map(d => d * RAD);   // 傾きは小さい方から試す
