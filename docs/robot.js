// COBOTTAの逆運動学と軌道。reachability/cobotta.py と同じ式。
// ロボット座標: 原点はJ1軸の足元、xは盤の奥へ、zは上。長さはm、角度はrad。
const TAU = 2 * Math.PI;
const wrap = a => ((a + Math.PI) % TAU + TAU) % TAU - Math.PI;

export class Arm {
  constructor(model) {
    this.k = model.ik;
    this.joints = model.joints;
  }

  margin(q) {
    return Math.min(...q.map((v, i) => Math.min(v - this.joints[i].lower, this.joints[i].upper - v)));
  }

  // 指先を真下に向けてpへ置く関節角。可動端から最も遠い解を返す。届かなければnull
  ik([x, y, z], yaw) {
    const k = this.k, r = Math.hypot(x, y);
    if (r <= k.wrist_side) return null;
    const side = Math.asin(k.wrist_side / r), rho = Math.sqrt(r * r - k.wrist_side ** 2);
    const w = z + k.tip + k.wrist_len - k.shoulder_z;
    const c = (rho * rho + w * w - k.upper_arm ** 2 - k.forearm ** 2) / (2 * k.upper_arm * k.forearm);
    if (Math.abs(c) > 1) return null;
    let best = null, most = 0;
    for (const [q1, rh] of [[Math.atan2(y, x) + side, rho], [Math.atan2(y, x) - Math.PI - side, -rho]]) {
      for (const b of [Math.acos(c), -Math.acos(c)]) {
        const q2 = Math.atan2(rh, w) - Math.atan2(k.forearm * Math.sin(b), k.upper_arm + k.forearm * Math.cos(b));
        const q3 = b + k.elbow_skew;
        const t = (q1 - yaw + Math.PI / 2) % Math.PI;
        const q = [wrap(q1), wrap(q2), wrap(q3), 0, wrap(Math.PI - q2 - q3), (t < 0 ? t + Math.PI : t) - Math.PI / 2];
        const m = this.margin(q);
        if (m > most) [best, most] = [q, m];
      }
    }
    return best;
  }

  // 直線に沿って動く軌道。関節の最高速度のspeed倍を超えない、滑らかな加減速にする
  line(from, to, yaw0, yaw1, speed, last) {
    const dist = Math.hypot(...to.map((v, i) => v - from[i]));
    const n = Math.max(2, Math.ceil(dist / 0.004), Math.ceil(Math.abs(yaw1 - yaw0) / 0.05));
    const qs = [];
    for (let i = 0; i <= n; i++) {
      const u = i / n, q = this.ik(from.map((v, j) => v + (to[j] - v) * u), yaw0 + (yaw1 - yaw0) * u);
      if (!q) throw new Error("届かない位置を通ります");
      const ref = qs.length ? qs[qs.length - 1][5] : last;    // 指は180度対称なので、手首は前の角度に近い方を選ぶ
      const near = [q[5] - Math.PI, q[5], q[5] + Math.PI]
        .filter(v => v > this.joints[5].lower + 0.05 && v < this.joints[5].upper - 0.05)
        .sort((a, b) => Math.abs(a - ref) - Math.abs(b - ref));
      q[5] = near[0];
      qs.push(q);
    }
    const s = [0];
    for (let i = 1; i < qs.length; i++)
      s.push(s[i - 1] + Math.max(1e-6, ...qs[i].map((v, j) => Math.abs(v - qs[i - 1][j]) / this.joints[j].vmax)));
    const total = s[s.length - 1], time = Math.max(1.5 * total / speed, 0.25);
    return {
      time, end: qs[qs.length - 1],
      at(t) {
        const v = Math.min(1, t / time), goal = (3 * v * v - 2 * v ** 3) * total;
        let lo = 0, hi = s.length - 1;
        while (hi - lo > 1) { const mid = (lo + hi) >> 1; if (s[mid] <= goal) lo = mid; else hi = mid; }
        const f = Math.min(1, (goal - s[lo]) / (s[hi] - s[lo]));
        return qs[lo].map((a, j) => a + (qs[hi][j] - a) * f);
      }
    };
  }
}

// 周りの駒に触れない、指の向きと開き量を選ぶ。neighboursは [dx, dy, 半径]、座標は対象の駒が原点
const FINGER = { half: 0.004, thick: 0.0075 };
export function chooseGrip(isKnight, radius, neighbours) {
  let best = { clear: -1 };
  for (let a = 0; a < 8; a++) {
    if (isKnight && a) break;                                  // ナイトは平らな面(y方向)をはさむ
    const yaw = a * Math.PI / 8, own = isKnight ? 0.0032 : radius;
    const u = [-Math.sin(yaw), Math.cos(yaw)], v = [Math.cos(yaw), Math.sin(yaw)];
    for (let open = own + 0.0015; open <= 0.0145; open += 0.0005) {
      let clear = open - own;
      for (const [x, y, r] of neighbours) {
        const along = Math.abs(x * u[0] + y * u[1]) - open, across = Math.abs(x * v[0] + y * v[1]);
        const dx = Math.max(0, -along, along - FINGER.thick), dy = Math.max(0, across - FINGER.half);
        clear = Math.min(clear, Math.hypot(dx, dy) - r);
      }
      if (clear > best.clear + 1e-6) best = { yaw, open, clear };
    }
  }
  return best;
}
