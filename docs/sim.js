// MuJoCoの世界と、ロボット・駒の操作。画面には依存しない(Nodeでも動く)。
// 世界座標: 原点は盤の底面中央、xは人から見て右、yは人からロボットへ、zは上。
// 人が白ならxはa→h、yは1→8。人が黒なら盤を180度回す(マスの色は変わらない)
import { Arm, SOFT, TILTS } from "./robot.js";

// 配置(m)。実機の資料の値
export const SQ = 0.034, TOP = 0.002;                           // 1マスの大きさ、盤の上面の高さ
const BASE_Y = 0.216;                                           // 盤の中心から土台の軸まで
export const BOX = { x: 0.181, y: BASE_Y - 0.148, w: 0.070, d: 0.090, h: 0.040, wall: 0.003 };   // 取った駒の箱(左右に1つずつ)。内寸と高さ
const NAMES = { k: "king", q: "queen", b: "bishop", n: "knight", r: "rook", p: "pawn" };
const LABEL = { king: "キング", queen: "クイーン", bishop: "ビショップ", knight: "ナイト", rook: "ルーク", pawn: "ポーン" };
const FINGER_SPEED = 0.04;    // 指(片側)の速さの上限(m/s)。公式の設定の値
const LOOSE = 0.003;          // 人が置く駒の、マスの中心からのずれの最大(m)
const CLEAR = 0.062 + 0.008, SPEED = 1;                         // 運ぶ駒の底の高さ(盤の上から)。キングの頭より8 mm上
const HOME = { p: [0.17, 0, 0.2], tilt: 0, spin: 0 };           // 待つ位置(ロボット座標)。ここにいる間は、2台のカメラから盤全体が見える
const VIA = [0.235, 0];                                         // まっすぐ行けないときに経由する所
const REST = [0.03, -0.06, 0.05], AWAY = -0.75;                 // 手を置いたままにする所と、カメラに写らない所まで引いた位置
const FINGER = { half: 0.005, thick: 0.007 };                   // 指の幅の半分と、ゴムを含む厚さ
const f = v => v.map(x => +x.toFixed(9)).join(" ");

export const seat = { white: true };                            // 人が白か。変えたら sim.reset() で並べ直す
export const squareXY = s => { const k = seat.white ? SQ : -SQ; return [("abcdefgh".indexOf(s[0]) - 3.5) * k, (+s[1] - 4.5) * k]; };
export const squareAt = (x, y) => {                             // squareXYの逆。盤の外ならnull
  const k = seat.white ? SQ : -SQ, f = Math.floor(x / k + 4), r = Math.floor(y / k + 4);
  return f >= 0 && f < 8 && r >= 0 && r < 8 ? "abcdefgh"[f] + (r + 1) : null;
};

function buildXML(model, pieces) {
  const j = model.joints, masses = [1.29, 0.39, 0.35, 0.35, 0.19, 0.03];
  let arm = "", close = "";
  j.forEach((o, i) => {
    arm += `<body name="J${i + 1}" pos="${f(o.pos)}" gravcomp="1"><joint name="q${i + 1}" axis="${f(o.axis)}" range="${o.lower * 180 / Math.PI} ${o.upper * 180 / Math.PI}" armature="0.05" damping="2"/>
      <inertial pos="0 0 0.03" mass="${masses[i]}" diaginertia="0.001 0.001 0.001"/>`;
    close += "</body>";
  });
  // 指: 印刷する指の形を箱に分けたもの。公式グリッパと同じく片側15 mmまで開き、力は6 Nに制限
  const finger = (name, s) => `<body name="${name}" gravcomp="1"><joint name="${name}" type="slide" axis="0 ${s} 0" range="0 0.015" damping="5" armature="0.02"/>
    <inertial pos="0 ${s * 0.004} 0.08" mass="0.0105" diaginertia="0.000008 0.000008 0.000001"/>
    ${model.finger.map(({ pos: [x, y, z], size }) => `<geom class="finger" type="box" size="${f(size)}" pos="${f([x, s * y, z])}"/>`).join("")}</body>`;
  const box = x => [[BOX.w / 2 + BOX.wall, BOX.d / 2 + BOX.wall, 0.001, 0, 0, 0.001],
    ...[-1, 1].flatMap(s => [[BOX.wall / 2, BOX.d / 2 + BOX.wall, BOX.h / 2, s * (BOX.w + BOX.wall) / 2, 0, BOX.h / 2],
      [BOX.w / 2, BOX.wall / 2, BOX.h / 2, 0, s * (BOX.d + BOX.wall) / 2, BOX.h / 2]])]
    .map(([a, b, c, u, v, z]) => `<geom type="box" size="${f([a, b, c])}" pos="${f([x + u, BOX.y + v, z])}" friction="0.8"/>`).join("");
  const bodies = pieces.map(p => {
    const d = model.pieces[p.type];
    return `<body name="${p.id}" pos="${f(p.pos)}" euler="0 0 ${p.white ? 90 : -90}"><freejoint name="${p.id}"/>
      <inertial pos="${f(d.com)}" mass="${d.mass}" diaginertia="${d.inertia.join(" ")}"/>
      ${d.geoms.map(g => `<geom class="piece" type="${g.type}" size="${f(g.size)}" pos="${f(g.pos)}"/>`).join("")}</body>`;
  }).join("");
  return `<mujoco><compiler angle="degree" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"><flag sleep="enable"/></option>
  <size memory="64M"/>
  <!-- 駒は数gと軽く、既定の柔らかい接触では6 Nで指が1.6 mmめり込む。硬くして実物に近づける(0.2 mm)。
       これ以上硬くすると計算が不安定になり、駒が跳ねる -->
  <default><default class="piece"><geom friction="0.8 0.002 0.0001" condim="4" solref="0.004 1" solimp="0.99 0.999 0.0005"/></default>
  <default class="finger"><geom friction="1 0.005 0.0001" condim="4" solref="0.004 1" solimp="0.99 0.999 0.0005"/></default></default>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.1"/>
    <geom name="board" type="box" size="${f([4 * SQ, 4 * SQ, TOP / 2])}" pos="0 0 ${TOP / 2}" friction="0.8"/>
    ${box(BOX.x)}${box(-BOX.x)}
    <body name="base" pos="0 ${BASE_Y} 0" euler="0 0 -90">${arm}
      <body name="hand" gravcomp="1"><inertial pos="0 0 0.018" mass="0.15" diaginertia="0.0001 0.0001 0.0001"/>
        <geom class="finger" type="cylinder" size="0.028 0.0171" pos="0 0 0.0181"/>${finger("left", 1)}${finger("right", -1)}</body>${close}</body>
    ${bodies}
  </worldbody>
  <equality><joint joint1="left" joint2="right" polycoef="0 1 0 0 0" solref="0.004 1"/></equality>
  <contact><exclude body1="left" body2="right"/><exclude body1="hand" body2="left"/><exclude body1="hand" body2="right"/></contact>
  <actuator>${j.map((o, i) => `<position joint="q${i + 1}" kp="4000" dampratio="1"/>`).join("")}
    <position joint="left" kp="3000" dampratio="1" forcerange="-6 6"/></actuator></mujoco>`;
}

export class Sim {
  // eyes はカメラ。ロボットは駒の本当の位置を使わず、これと指の開きだけに頼る
  //   look(pieces): 2台で撮り、盤上の駒の位置 [x, y] を返す(見つからない駒はnull)
  //   before(tip) / held(tip, piece): つかむ前と持ち上げた後を撮る。heldは持てていればtrue
  constructor(mj, model, eyes, random = Math.random) {
    this.eyes = eyes;
    this.random = random;
    this.mj = mj;
    this.model = model;
    this.arm = new Arm(model);
    this.pieces = [];
    const back = "rnbqkbnr";
    for (const white of [true, false]) {
      for (let i = 0; i < 8; i++) {
        this.add(white, back[i], "abcdefgh"[i] + (white ? 1 : 8));
        this.add(white, "p", "abcdefgh"[i] + (white ? 2 : 7));
      }
    }
    // 昇格用の予備のクイーン(各色2個)は、人の側の机に置いておく
    for (const [i, x] of [-0.204, -0.17, 0.17, 0.204].entries())
      this.pieces.push({ id: "spare" + i, type: "queen", white: i > 1, square: null, home: null, spare: true, pos: [x, -0.19, 0] });
    this.m = mj.MjModel.from_xml_string(buildXML(model, this.pieces));
    this.d = new mj.MjData(this.m);
    const id = (kind, name) => mj.mj_name2id(this.m, kind, name);
    const BODY = 1, JOINT = 3;
    this.links = ["base", "J1", "J2", "J3", "J4", "J5", "J6", "hand", "left", "right"].map(n => id(BODY, n));
    for (const p of this.pieces) {
      p.body = id(BODY, p.id);
      p.q = this.m.jnt_qposadr[id(JOINT, p.id)];
      p.v = this.m.jnt_dofadr[id(JOINT, p.id)];
    }
    this.queue = [];
    this.home = this.arm.ik(HOME.p);
    this.reset();
  }

  add(white, letter, square) {
    const [x, y] = squareXY(square);
    this.pieces.push({ id: (white ? "w" : "b") + letter + square, type: NAMES[letter], white, square, home: square, spare: false, pos: [x, y, TOP] });
  }

  reset(board) {
    this.mj.mj_resetData(this.m, this.d);
    this.clear();
    this.at = { ...HOME, q: this.home };                        // 予定の終わりでの、指先の位置と向き、関節角
    this.home.forEach((v, i) => { this.d.qpos[i] = v; this.d.ctrl[i] = v; });
    for (const p of this.pieces) { p.square = p.home; p.out = p.boxed = false; p.slot = null; }
    this.hand = null;                                           // 人の手(つまむ指先)の位置。盤のそばに無ければnull
    this.rest = false;                                          // 手を盤の上に置いたままにするか
    this.belief = new Map();
    if (board) this.arrange(board);
    else for (const p of this.pieces) if (p.square) this.put(p, this.loose([...squareXY(p.square), TOP]));
    this.mj.mj_forward(this.m, this.d);
  }

  // 人が置いたときの、マスの中心からの不ぞろい
  loose([x, y, z]) {
    const r = LOOSE * Math.sqrt(this.random()), a = 2 * Math.PI * this.random();
    return [x + r * Math.cos(a), y + r * Math.sin(a), z];
  }

  // 局面(chess.jsのboard())どおりに駒を置き直す
  arrange(board) {
    const want = [];
    board.flat().forEach(c => c && want.push({ type: NAMES[c.type], white: c.color === "w", square: c.square }));
    for (const p of this.pieces) { p.square = null; p.out = p.boxed = false; p.slot = null; }
    for (const exact of [true, false])
      for (const w of want) {
        if (w.done) continue;
        const p = this.pieces.find(p => !p.square && p.type === w.type && p.white === w.white && (exact ? p.home === w.square : true));
        if (p) { p.square = w.square; w.done = true; }
      }
    for (const p of this.pieces) {
      if (p.square) this.put(p, this.loose([...squareXY(p.square), TOP]));
      else if (p.spare) this.put(p, p.pos);
      else if (p.white === seat.white) {                                       // 箱の中に立てて並べ直す
        const n = this.pieces.filter(o => o.boxed).length, i = n >> 1;
        p.out = p.boxed = true;
        p.slot = this.traySlot(n);
        this.put(p, [(n % 2 ? -1 : 1) * BOX.x + (i % 3 - 1) * 0.0225, BOX.y + (Math.floor(i / 3) - 1) * 0.03, TOP]);
      } else { p.out = true; this.put(p, this.sideSlot(), true); }
    }
  }

  on(square) { return this.pieces.find(p => p.square === square); }
  position(p) { const i = p.body * 3; return Array.from(this.d.xpos.slice(i, i + 3)); }
  tilt(p) { return Math.acos(Math.min(1, this.d.xmat[p.body * 9 + 8])) * 180 / Math.PI; }

  put(p, [x, y, z], out = false) {
    const h = Math.SQRT1_2;
    this.d.qpos.set([x, y, z, h, 0, 0, p.white === seat.white ? h : -h], p.q);
    this.d.qvel.fill(0, p.v, p.v + 6);
    if (out) p.slot = [x, y, z];
  }

  // ロボットが取った駒を放す所。左右の箱に交互に、少しずつ場所を変えて落とす
  traySlot(n = this.pieces.filter(p => p.boxed).length) {
    const [x, y] = [[-12, -25], [12, 0], [-12, 25], [12, -25], [-12, 0], [12, 25], [0, -12], [0, 12]][(n >> 1) % 8];
    return [(n % 2 ? -1 : 1) * BOX.x + x / 1e3, BOX.y + y / 1e3, BOX.h + 0.004];
  }
  inBox(p) {
    const [x, y, z] = this.position(p);
    return Math.abs(Math.abs(x) - BOX.x) < BOX.w / 2 && Math.abs(y - BOX.y) < BOX.d / 2 && z < BOX.h;
  }

  // 人が取った駒の置き場(手前の机の上)
  sideSlot() {
    for (let i = 0; i < 24; i++) {
      const s = [(i % 8 - 3.5) * SQ, -0.19 - Math.floor(i / 8) * SQ, 0];
      if (!this.pieces.some(p => p.out && p.slot && Math.hypot(p.slot[0] - s[0], p.slot[1] - s[1]) < 0.01)) return s;
    }
  }

  toRobot([x, y]) { return [BASE_Y - y, x]; }

  // カメラで撮り、盤上の駒の位置を覚える
  observe(on) {
    const at = this.eyes.look(on);
    this.scene = on;
    this.belief = new Map(on.map(({ piece, square }, i) => [piece, at[i] ?? squareXY(square)]));
    return at;
  }

  // ロボットが思っている駒の位置。盤上はカメラ、盤の外は自分や人が置いた場所
  believed(p) { return this.belief.get(p) ?? p.slot ?? (p.spare ? p.pos : squareXY(p.square)); }

  // 場所xyで駒pをつかむ(放す)とき、指が周りの駒と箱の壁に触れない開き量を選ぶ。clearは一番狭い所のすき間(m)。
  // 手を傾けると指は上ほど横へ張り出すので、高さごとに、周りの駒のその高さでの太さと比べる
  chooseOpen(p, xy, tilt, spin) {
    const { grip, grasp } = this.model.pieces[p.type], lean = Math.tan(tilt), c = Math.cos(spin), s = Math.sin(spin), near = [];
    for (const o of this.pieces) {
      if (o === p || o.boxed) continue;
      const at = this.believed(o), dx = at[0] - xy[0], dy = at[1] - xy[1];
      if (Math.hypot(dx, dy) > 0.07) continue;
      this.model.pieces[o.type].profile.forEach((wide, k) => {
        const up = (k + 1) / 1e3 - grasp, y = dy - up * lean;
        if (up > -0.001) near.push([Math.abs(dx * c - y * s), Math.max(0, Math.abs(dx * s + y * c) - FINGER.half), wide]);
      });
    }
    // 箱の壁までの余裕。端の列では、指を大きく開くと外側が壁に当たる
    const wall = Math.abs(xy[1] - BOX.y) < BOX.d / 2 + BOX.wall + 0.015 ? BOX.x - BOX.w / 2 - BOX.wall - Math.abs(xy[0]) - FINGER.thick : 1;
    const room = q => near.reduce((least, [along, across, wide]) => Math.min(least, Math.hypot(Math.max(0, q - along, along - q - FINGER.thick), across) - wide), wall - q);
    const shut = room(grip);                                   // 駒をはさんで閉じた指でも、隣の駒に触れないこと
    let best = { clear: -1 };
    for (let q = grip + 0.0015; q <= 0.015; q += 0.0005) {
      const clear = Math.min(q - grip, shut, room(q));
      if (clear > best.clear) best = { open: q - this.model.gap / 2, clear };
    }
    return best;
  }

  // 1つの駒をつかんで置く動作を予約する。removedは、置くときにはもう無い駒
  robotMove(p, to, note, done) {
    this.queue.push({ start: () => this.planMove(p, to, note, done) });
  }

  // つかみ損ねたら、腕をどけてカメラで見直し、もう一度つかむ。3回だめか、駒が見つからなければ人に頼む
  retry(p, to, note, done, tries) {
    this.steps = null;
    this.queue.shift();
    const again = [];
    this.goHome(again);
    again.push({
      start: () => {
        const at = this.observe(this.scene), i = this.scene.findIndex(o => o.piece === p);
        const lost = i >= 0 && !at[i], ask = tries >= 3 || lost;
        this.queue.splice(1, 0, ask
          ? { start: () => { this.onEvent?.("help", p); this.handMove(p, to, 0.9); return [{ label: `${note}を人に置いてもらっています`, time: 0.1, end: () => this.placed(p, to) }]; } }
          : { start: () => this.planMove(p, to, note, done, tries + 1) });
        return [{ label: "カメラで見直しています", time: 0.6 }];
      }
    });
    this.queue.unshift(...again);
  }

  placed(p, to) {
    this.belief.set(p, to);
    this.scene = this.scene.filter(o => o.piece !== p);
    if (p.square) this.scene.push({ piece: p, type: p.type, white: p.white, square: p.square });
  }

  // いまの姿勢からgoalまで動く。まっすぐだと土台に近すぎて通れないときは、盤の中央の上を回る
  travel(goal, speed) {
    const from = this.at;
    let paths;
    try { paths = [this.arm.line(from, goal, speed, from.q)]; } catch {
      const via = { p: [...VIA, Math.max(from.p[2], goal.p[2])], tilt: 0, spin: goal.spin }, first = this.arm.line(from, via, speed, from.q);
      paths = [first, this.arm.line(via, goal, speed, first.end)];
    }
    this.at = { ...goal, q: paths.at(-1).end };
    return paths;
  }

  planMove(p, to, note, done, tries = 1) {
    const { at } = this;
    try { return this.planGrip(p, to, note, done, tries); } catch (e) {   // 指が入らない、届かないときは人に頼む
      this.at = at;
      return [{ label: e.message, time: 0.3, end: () => this.retry(p, to, note, done, 3) }];
    }
  }

  // 手の傾きを選び、動作の軌道を決める。つかむときと置くときの傾きが違うと、駒が傾いて着地する。そこで、
  //   同じ傾きのまま運ぶか、途中で手首を半回転させて逆の傾きで置く(半回転すると、駒から見た手の傾きは同じになる)。
  // ナイトは前後があるので半回転させない
  // 指が周りの駒から1 mm以上離れる傾きを先に探し、なければ、触れないだけの傾きを探す
  chooseRoute(p, from, to, low = this.model.pieces[p.type].grasp) {
    let tight = false;
    const start = this.at, spot = (xy, h, tilt, spin) => ({ p: [...this.toRobot(xy), TOP + h], tilt, spin });
    const hold = this.model.pieces[p.type].grasp, drop = to[2] - TOP + hold + 0.0005, over = Math.max(CLEAR + hold, drop), near = Math.round(start.spin / Math.PI) * Math.PI;
    const reach = (xy, h, tilt) => [h, over].every(z => this.arm.ik(spot(xy, z, tilt, 0).p, tilt));
    for (const need of [0.001, 0]) for (const tilt of TILTS) {
      if (!reach(from, low, tilt)) continue;
      // [回す角度, つかむときに先に回しておく角度]。手首が回りきらない所では、半回転より13度手前で止める
      for (const [half, ahead] of p.type === "knight" ? [[0, 0]] : [[0, 0], [Math.PI, 0], [Math.PI - 0.22, 0], [Math.PI - 0.22, 0.22], [Math.PI - 0.22, 0.11]]) {
        const last = half ? -tilt : tilt;
        if ((half && !tilt) || !reach(to, drop, last)) continue;
        for (const turn of [0, Math.PI, -Math.PI])
          for (const spin of half ? [half, -half] : [0]) {
            const a = near + turn + Math.sign(spin) * ahead, b = a + spin;
            const take = this.chooseOpen(p, from, tilt, a), leave = to[2] > TOP ? take : this.chooseOpen(p, to, last, b);
            if (Math.min(take.clear, leave.clear) < need) { tight = true; continue; }
            this.at = start;
            try {
              const go = (goal, speed) => { const paths = this.travel(goal, speed); return { paths, end: this.at }; };
              return {
                tilt, open: take.open, release: leave.open, clear: Math.min(take.clear, leave.clear), above: go(spot(from, over, tilt, a), SPEED), down: go(spot(from, low, tilt, a), SPEED * 0.6), up: go(spot(from, over, tilt, a), SPEED * 0.6),
                carry: go(spot(to, over, last, b), SPEED), place: go(spot(to, drop, last, b), SPEED * 0.6), away: go(spot(to, over, last, b), SPEED * 0.8)
              };
            } catch { /* 途中で届かないか、手首が回りきらない。次の案へ */ }
          }
      }
    }
    this.at = start;
    throw new Error(tight ? `${LABEL[p.type]}の周りに指が入りません` : "腕が届きません");
  }

  planGrip(p, to, note, done, tries) {
    const from = this.believed(p), boxed = to[2] > TOP;
    const low = this.fault ? this.model.pieces[p.type].height + 0.004 : undefined;   // faultは試験用。手を下ろしきらず、駒の上で空振りする
    this.fault = false;
    const route = this.chooseRoute(p, from, to, low), steps = [];
    this.moving = p;
    const go = (label, { paths }) => paths.forEach((path, i) => steps.push({ label, path, time: path.time + (i === paths.length - 1 ? 0.12 : 0) }));
    const grip = (label, open) => steps.push({ label, open, time: 1 });
    grip("指を開いています", route.open);
    go(`${note}の上へ動いています`, route.above);
    steps.push({ label: "カメラで、つかむ前を撮っています", time: 0.1, end: () => this.eyes.before(this.tipNow()) });
    go(`${note}に手を下ろしています`, route.down);
    grip(`${note}をつかんでいます`, 0);
    go(`${note}を持ち上げています`, route.up);
    steps.push({
      label: "指の開きとカメラで、つかめたか確かめています", time: 0.3, end: () => {
        const seen = this.eyes.held(this.tipNow(), p), held = seen && this.gap() > 0.004;   // 指が閉じきっていれば、何も持っていない
        this.onEvent?.(held ? "held" : "missed", p);
        if (held) return;
        this.at = route.up.end;                                // 運ぶ予定を取り消し、いまの姿勢から続ける
        this.retry(p, to, note, done, tries);
      }
    });
    go(`${note}を運んでいます`, route.carry);
    go(boxed ? `${note}を箱へ下ろしています` : `${note}を置いています`, route.place);
    grip(`${note}を放しています`, route.release);
    go("手を上げています", route.away);
    steps.push({ label: "手を上げています", time: 0.1, end: () => { this.placed(p, to); done?.(this.report(p, to)); } });
    return steps;
  }

  report(p, to) {
    if (p.boxed) return { piece: p, ok: this.inBox(p) };
    const [x, y, z] = this.position(p), error = Math.hypot(x - to[0], y - to[1]) * 1e3, tilt = this.tilt(p);
    return { piece: p, error, tilt, ok: error < 4 && tilt < 3 && Math.abs(z - to[2]) < 0.002 };
  }

  // 左右の指のすき間(m)。実機のグリッパも、いまの開きを返す
  gap() { return 2 * this.d.qpos[6] + this.model.gap; }

  // いまの指先の位置(世界座標)。関節の角度だけからわかる
  tipNow() {
    const b = this.links[7], z = [2, 5, 8].map(i => this.d.xmat[b * 9 + i]);
    return z.map((v, i) => this.d.xpos[b * 3 + i] + v * this.model.ik.tip);
  }

  goHome(queue = this.queue) {
    queue.push({
      start: () => {
        const near = Math.round(this.at.spin / Math.PI) * Math.PI;
        for (const turn of [0, Math.PI, -Math.PI])
          try { return this.travel({ ...HOME, spin: near + turn }, SPEED).map(path => ({ label: "元の位置へ戻っています", path, time: path.time })); } catch { /* 手首が回りきらない。逆に回す */ }
        throw new Error("元の位置へ戻れません");
      }
    });
  }

  then(action) { this.queue.push({ start: () => [{ label: "", time: 0, end: action }] }); }

  // 人の手の代わりに、駒を持ち上げて動かす(物理ではなく位置を直接動かす)
  handMove(p, to, time, done) {
    this.hands.push({ p, to, time, t: -0.35, done });
  }

  get busy() { return this.queue.length > 0 || this.hands.length > 0 || (this.hand !== null && !this.rest); }
  get label() { return this.steps?.[0]?.label ?? ""; }

  step() {
    const dt = 0.002;
    const h = this.hands[0];
    if (h) {
      h.t += dt;
      if (h.t < 0) {                                            // 手を伸ばす
        this.reachOut(this.above(h.p), h.t + 0.35 + dt);
        this.mj.mj_step(this.m, this.d);
        return;
      }
      h.from ??= this.position(h.p);
      const u = Math.min(1, h.t / h.time), ease = v => { v = Math.max(0, Math.min(1, v)); return 3 * v * v - 2 * v ** 3; };
      const s = ease((u - 0.25) / 0.5), up = 0.08 * (ease(u / 0.25) - ease((u - 0.75) / 0.25));   // 真上に上げてから運ぶ
      this.put(h.p, [h.from[0] + (h.to[0] - h.from[0]) * s, h.from[1] + (h.to[1] - h.from[1]) * s,
        h.from[2] + (h.to[2] - h.from[2]) * s + up]);
      this.hand = [h.from[0] + (h.to[0] - h.from[0]) * s, h.from[1] + (h.to[1] - h.from[1]) * s, h.from[2] + (h.to[2] - h.from[2]) * s + up + this.model.pieces[h.p.type].height * 0.8];
      if (u === 1) { this.hands.shift(); h.done?.(); }
    } else if (this.rest) this.reachOut(REST, 0.2);
    else if (this.hand) {                                       // 手を引く
      this.hand[2] = Math.min(0.12, this.hand[2] + 0.4 * dt);
      if (this.hand[2] > 0.08) this.hand[1] -= 0.9 * dt;
      if (this.hand[1] < AWAY) this.hand = null;
    }
    if (this.queue.length && !this.hands.length && (!this.hand || this.queue[0].eager)) {   // ロボットは、人の手が離れてから動く
      if (!this.steps) { this.steps = this.queue[0].start(); this.t = 0; }
      const s = this.steps[0];
      if (s.path) s.path.at(this.t).forEach((v, i) => { this.d.ctrl[i] = v; });
      if (s.open !== undefined) {                               // 指は一気に閉じず、少しずつ動かす
        if (this.t === 0) {
          this.wasOpen = this.d.qpos[6];                      // 駒をはさんでいるときは、指令の値よりも開いた所で止まっている
          this.span = Math.max(0.1, 1.5 * Math.abs(s.open - this.wasOpen) / (FINGER_SPEED * SOFT.rate * 0.98));   // 途中の最高の速さは平均の1.5倍
          s.time = this.span + 0.15;
        }
        const u = Math.min(1, this.t / this.span);
        this.d.ctrl[6] = this.wasOpen + (s.open - this.wasOpen) * (3 * u * u - 2 * u ** 3);
      }
      this.t += dt;
      if (this.t >= s.time) {
        this.steps.shift();
        this.t = 0;
        if (!this.steps.length) { this.steps = null; this.queue.shift(); }
        s.end?.();
      }
    }
    this.mj.mj_step(this.m, this.d);
  }

  above(p) { const [x, y, z] = this.position(p); return [x, y, z + this.model.pieces[p.type].height * 0.8]; }
  reachOut(to, left) {                                          // left秒で着く速さで、手をtoへ近づける
    this.hand ??= [to[0], AWAY, 0.12];
    const k = Math.min(1, 0.002 / Math.max(0.002, 0.35 - left + 0.002));
    this.hand = this.hand.map((v, i) => v + (to[i] - v) * Math.max(k, 0.008));
  }

  clear() { this.queue = []; this.steps = null; this.hands = []; }
}

// chess.jsの指し手を、駒の動きに分解して実行する。robot=trueならロボット、falseなら人の手
// 試験用(sim.sloppy)。隣の空いたマスとの境目の位置を返し、手を読み取れない置き方にする
function astray(sim, square) {
  const next = [[0, -1], [0, 1], [1, 0], [-1, 0]].find(([a, b]) => {
    const f = "abcdefgh".indexOf(square[0]) + a, r = +square[1] + b;
    return f >= 0 && f < 8 && r > 0 && r < 9 && !sim.on("abcdefgh"[f] + r);
  });
  if (!sim.sloppy || !next) return null;
  sim.sloppy = false;
  const [x, y] = squareXY(square), side = seat.white ? 1 : -1;
  return [x + next[0] * side * SQ / 2, y + next[1] * side * SQ / 2, TOP];
}

export function playMove(sim, move, robot, onPlaced) {
  const on = sim.pieces.filter(p => p.square).map(p => ({ piece: p, type: p.type, white: p.white, square: p.square }));
  const piece = sim.on(move.from), taken = move.isEnPassant?.() ? sim.on(move.to[0] + move.from[1]) : move.captured && sim.on(move.to);
  const spot = s => [...squareXY(s), TOP];
  const jobs = [];
  if (taken) {
    taken.square = null;
    jobs.push([taken, () => { const s = robot ? sim.traySlot() : sim.sideSlot(); taken.out = true; taken.boxed = robot; taken.slot = s; return s; }, `取る${LABEL[taken.type]}`]);
  }
  jobs.push([piece, () => spot(move.to), LABEL[piece.type]]);
  piece.square = move.to;
  if (move.flags.includes("k") || move.flags.includes("q")) {
    const king = move.flags.includes("k"), rook = sim.on((king ? "h" : "a") + move.from[1]), to = (king ? "f" : "d") + move.from[1];
    rook.square = to;
    jobs.push([rook, () => spot(to), LABEL.rook]);
  }
  if (robot) sim.queue.push({ start: () => { sim.observe(on); return [{ label: "カメラで駒の位置を調べています", time: 0.6 }]; } });
  for (const [p, to, note] of jobs) {
    if (robot) sim.robotMove(p, to(), note, r => onPlaced?.(r));
    else sim.handMove(p, p === piece && astray(sim, move.to) || (p.square ? sim.loose(to()) : to()), 0.9);
  }
  if (robot) {
    sim.goHome();
    // 最後にカメラで、盤上の駒がすべて正しいマスにあるか確かめる。直したら、直った後の盤ももう一度見る
    const verify = left => ({
      start: () => {
        const scene = sim.scene, at = sim.observe(scene);
        const wrong = scene.filter((o, i) => { const [x, y] = squareXY(o.square); return !at[i] || Math.hypot(at[i][0] - x, at[i][1] - y) > 0.005; });
        // 人が直すときは、途中で落ちた「取った駒」も先に片付ける
        if (wrong.length) for (const p of sim.pieces) if (p.out && p.slot && (p.boxed ? !sim.inBox(p) : sim.tilt(p) > 3 || Math.hypot(...sim.position(p).map((v, i) => v - p.slot[i])) > 0.004)) sim.handMove(p, p.slot, 0.6);
        for (const o of wrong) { sim.onEvent?.("moved", o.piece); sim.handMove(o.piece, spot(o.square), 0.9); }
        if (wrong.length && left) sim.queue.splice(1, 0, verify(left - 1));
        return [{ label: "カメラで、盤を確かめています", time: 0.4 }];
      }
    });
    sim.queue.push(verify(3));
  }
  if (move.promotion) {
    // 昇格は予備のクイーンと入れ替える(ここだけは物理を使わない)
    const swap = () => {
      const q = sim.pieces.find(o => o.type === "queen" && o.white === piece.white && !o.square);
      if (!q) return;
      const old = q.out ? q.slot : q.pos;
      q.square = move.to; q.out = q.boxed = false; q.slot = null;
      piece.square = null; piece.out = true;
      sim.put(q, spot(move.to));
      sim.put(piece, old, true);
    };
    if (robot) sim.then(swap); else sim.hands[sim.hands.length - 1].done = swap;
  }
}
