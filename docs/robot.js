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

// ソフトリミット。速度と加速度は上限のrate倍まで、関節の角度は可動端のedge(rad)手前までしか使わない
export const SOFT = { rate: 0.8, edge: 3 * RAD };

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

  // 使ってよい範囲(可動端のSOFT.edge手前)までの余裕(rad)。負なら範囲外
  margin(q) {
    return Math.min(...q.map((v, i) => Math.min(v - this.joints[i].lower, this.joints[i].upper - v))) - SOFT.edge;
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

  // 直線に沿って動く軌道。from/toは {p, tilt, spin}、q0は今の関節角。速度は上限の SOFT.rate×speed 倍、加速度は SOFT.rate 倍を超えない
  line(from, to, speed, q0) {
    const dist = Math.hypot(...to.p.map((v, i) => v - from.p[i]));
    const n = Math.max(4, Math.ceil(dist / 0.004), Math.ceil(Math.abs(to.tilt - from.tilt) / 0.05), Math.ceil(Math.abs(to.spin - from.spin) / 0.05));
    const mix = (a, b, u) => a + (b - a) * u, qs = [q0], s = [0];
    for (let i = 1; i <= n; i++) {
      const u = i / n, old = qs[i - 1], q = this.ik(from.p.map((v, j) => mix(v, to.p[j], u)), mix(from.tilt, to.tilt, u), mix(from.spin, to.spin, u), old);
      if (!q || q.some((v, j) => Math.abs(v - old[j]) > 0.35)) throw new Error("届かない位置を通ります");
      qs.push(q);
      s.push(s[i - 1] + Math.max(1e-7, Math.hypot(...q.map((v, j) => (v - old[j]) / this.joints[j].vmax))));
    }
    const curve = spline(s, qs), total = s[n];
    // 道のりに沿った速度と加速度への効き方を、細かく調べておく
    const m = 3 * n, rows = Array.from({ length: m + 1 }, (_, i) => curve(total * i / m));
    let best = null;
    for (const ramp of [0.5, 0.4, 0.3, 0.2, 0.12]) {             // 加減速にあてる時間の割合。一番早く着くものを選ぶ
      let fast = 0, hard = 0;                                   // 1秒で動くとしたときの、上限に対する比
      for (let i = 0; i <= 80; i++) {
        const [w, dw, ddw] = pace(i / 80, ramp), { d, dd } = rows[Math.round(w * m)];
        this.joints.forEach((j, k) => {
          fast = Math.max(fast, Math.abs(d[k] * dw * total) / j.vmax);
          hard = Math.max(hard, Math.abs(d[k] * ddw * total + dd[k] * (dw * total) ** 2) / j.amax);
        });
      }
      const time = Math.max(fast / (SOFT.rate * 0.98 * speed), Math.sqrt(hard / (SOFT.rate * 0.95)), 0.25);   // 0.98と0.95は、調べる刻みの粗さの分
      if (!best || time < best.time) best = { time, ramp };
    }
    const { time, ramp } = best;
    return { time, end: qs[n], at: t => t >= time ? qs[n] : curve(pace(Math.max(0, t / time), ramp)[0] * total).q };
  }
}

// 進み具合(0〜1)と、その速さ、加速度。uは時間(0〜1)。rampの間でゆっくり速くなり、同じだけかけてゆっくり止まる
function pace(u, ramp) {
  if (u > 0.5) { const [w, d, dd] = pace(1 - u, ramp); return [1 - w, d, -dd]; }
  const top = 1 / (1 - ramp), v = Math.min(1, u / ramp);
  return u < ramp ? [top * ramp * (v ** 3 - v ** 4 / 2), top * (3 * v * v - 2 * v ** 3), top * 6 * (v - v * v) / ramp]
    : [top * (u - ramp / 2), top, 0];
}

// 点の列qs(位置s)を通る、速度も加速度もつながる曲線(自然3次スプライン)。位置q、1階微分d、2階微分ddを返す
function spline(s, qs) {
  const n = s.length - 1, h = s.slice(1).map((v, i) => v - s[i]), c = [], bends = qs[0].map((_, k) => {
    const z = Array(n + 1).fill(0);
    for (let i = 1; i < n; i++) {
      const p = 2 * (h[i - 1] + h[i]) - (i > 1 ? h[i - 1] * c[i - 1] : 0);
      c[i] = h[i] / p;
      z[i] = (6 * ((qs[i + 1][k] - qs[i][k]) / h[i] - (qs[i][k] - qs[i - 1][k]) / h[i - 1]) - h[i - 1] * z[i - 1]) / p;
    }
    for (let i = n - 1; i > 0; i--) z[i] -= c[i] * z[i + 1];
    return z;
  });
  return at => {
    let lo = 0, hi = n;
    while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (s[mid] <= at) lo = mid; else hi = mid; }
    const g = h[lo], a = (s[hi] - at) / g, b = 1 - a, q = [], d = [], dd = [];
    qs[lo].forEach((p, k) => {
      const e = qs[hi][k], y = bends[k][lo], z = bends[k][hi];
      q.push(a * p + b * e + ((a ** 3 - a) * y + (b ** 3 - b) * z) * g * g / 6);
      d.push((e - p) / g + ((1 - 3 * a * a) * y + (3 * b * b - 1) * z) * g / 6);
      dd.push(a * y + b * z);
    });
    return { q, d, dd };
  };
}

export const TILTS = [0, -4, 4, -8, 8, -12, 12, -16, 16, -20, 20, -24, 24].map(d => d * RAD);   // 傾きは小さい方から試す
