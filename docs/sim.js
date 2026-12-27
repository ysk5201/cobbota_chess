// MuJoCoの世界と、ロボット・駒の操作。画面には依存しない(Nodeでも動く)。
// 世界座標: 原点は盤の底面中央、xはa→h、yは1→8、zは上。ロボットはランク8側(黒番)に座る。
import { Arm, chooseGrip } from "./robot.js";

export const SQ = 0.022, TOP = 0.02;
const NAMES = { k: "king", q: "queen", b: "bishop", n: "knight", r: "rook", p: "pawn" };
const LABEL = { king: "キング", queen: "クイーン", bishop: "ビショップ", knight: "ナイト", rook: "ルーク", pawn: "ポーン" };
const CLOSE = 0.3;            // 指を開閉する時間(秒)
const LOOSE = 0.002;          // 人が置く駒の、マスの中心からのずれの最大(m)
const HOME = [0.06, -0.2, 0.17], CLEAR = 0.010, HOLD_Z = { knight: 0.0125 }, SPEED = 0.6;
// 盤の上を空けて待つ位置。ここにいる間に上カメラで撮る
const f = v => v.map(x => +x.toFixed(9)).join(" ");

export const squareXY = s => [("abcdefgh".indexOf(s[0]) - 3.5) * SQ, (+s[1] - 4.5) * SQ];

function buildXML(model, pieces, baseY) {
  const j = model.joints, masses = [1.29, 0.39, 0.35, 0.35, 0.19, 0.03];
  let arm = "", close = "";
  j.forEach((o, i) => {
    arm += `<body name="J${i + 1}" pos="${f(o.pos)}" gravcomp="1"><joint name="q${i + 1}" axis="${f(o.axis)}" range="${o.lower * 180 / Math.PI} ${o.upper * 180 / Math.PI}" armature="0.05" damping="2"/>
      <inertial pos="0 0 0.03" mass="${masses[i]}" diaginertia="0.001 0.001 0.001"/>`;
    close += "</body>";
  });
  // 指: 内側の面(y=0)から外へ。公式グリッパと同じく片側15 mmまで開き、力は6 Nに制限
  const finger = (name, s) => `<body name="${name}" gravcomp="1"><joint name="${name}" type="slide" axis="0 ${s} 0" range="0 0.015" damping="5" armature="0.02"/>
    <inertial pos="0 ${s * 0.003} 0.055" mass="0.01" diaginertia="0.000002 0.000002 0.000001"/>
    <geom class="finger" type="box" size="0.004 0.0025 0.0205" pos="0 ${s * 0.0025} 0.0565"/>
    <geom class="finger" type="box" size="0.004 0.0033 0.012" pos="0 ${s * 0.0042} 0.0475"/></body>`;
  const bodies = pieces.map(p => {
    const d = model.pieces[p.type];
    return `<body name="${p.id}" pos="${f(p.pos)}" euler="0 0 ${p.white ? 90 : -90}"><freejoint name="${p.id}"/>
      <inertial pos="${f(d.com)}" mass="${d.mass}" diaginertia="${d.inertia.join(" ")}"/>
      ${d.geoms.map(g => `<geom class="piece" type="${g.type}" size="${f(g.size)}" pos="${f(g.pos)}"/>`).join("")}</body>`;
  }).join("");
  return `<mujoco><compiler angle="degree" autolimits="true"/>
  <option timestep="0.002" integrator="implicitfast" cone="elliptic" impratio="10"><flag sleep="enable"/></option>
  <size memory="64M"/>
  <!-- 駒は約1 gと軽く、既定の柔らかい接触では6 Nで指が1.6 mmめり込む。硬くして実物に近づける(0.2 mm)。
       これ以上硬くすると計算が不安定になり、駒が跳ねる -->
  <default><default class="piece"><geom friction="0.8 0.002 0.0001" condim="4" solref="0.004 1" solimp="0.99 0.999 0.0005"/></default>
  <default class="finger"><geom friction="1 0.005 0.0001" condim="4" solref="0.004 1" solimp="0.99 0.999 0.0005"/></default></default>
  <worldbody>
    <geom name="table" type="plane" size="1 1 0.1"/>
    <geom name="board" type="box" size="0.1035 0.101 0.01" pos="0 0 0.01" friction="0.8"/>
    <geom name="tray1" type="box" size="0.0225 0.066 0.01" pos="0.131 0.022 0.01" friction="0.8"/>
    <geom name="tray2" type="box" size="0.0225 0.066 0.01" pos="-0.131 0.022 0.01" friction="0.8"/>
    <body name="base" pos="0 ${baseY} 0" euler="0 0 -90">${arm}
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
    // eyes はカメラ。ロボットは駒の本当の位置を使わず、これだけに頼る
  //   look(pieces): 上カメラで撮り、盤上の駒の位置 [x, y] を返す(見つからない駒はnull)
  //   before(tip) / held(tip, piece): 横カメラで、つかむ前と持ち上げた後を撮る。heldは持てていればtrue
  constructor(mj, model, eyes, random = Math.random) {
    this.eyes = eyes;
    this.random = random;
    this.mj = mj;
    this.model = model;
    this.arm = new Arm(model);
    this.baseY = 0.101 + model.placement_mm.distance / 1e3;
    this.pieces = [];
    const back = "rnbqkbnr";
    for (const white of [true, false]) {
      for (let i = 0; i < 8; i++) {
        this.add(white, back[i], "abcdefgh"[i] + (white ? 1 : 8));
        this.add(white, "p", "abcdefgh"[i] + (white ? 2 : 7));
      }
    }
    // 昇格用の予備のクイーン(各色2個)は、人の側の机に置いておく
    for (const [i, x] of [-0.176, -0.154, 0.154, 0.176].entries())
      this.pieces.push({ id: "spare" + i, type: "queen", white: i > 1, square: null, home: null, spare: true, pos: [x, -0.135, 0] });
    this.m = mj.MjModel.from_xml_string(buildXML(model, this.pieces, this.baseY));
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
    this.home = this.arm.ik(HOME, 0);
    this.reset();
  }

  add(white, letter, square) {
    const [x, y] = squareXY(square);
    this.pieces.push({ id: (white ? "w" : "b") + letter + square, type: NAMES[letter], white, square, home: square, spare: false, pos: [x, y, TOP] });
  }

  reset(board) {
    this.mj.mj_resetData(this.m, this.d);
    this.clear();
    this.tip = [...HOME];
    this.yaw = 0;
    this.last = this.home[5];
    this.home.forEach((v, i) => { this.d.qpos[i] = v; this.d.ctrl[i] = v; });
    for (const p of this.pieces) { p.square = p.home; p.out = false; p.slot = null; }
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
    for (const p of this.pieces) { p.square = null; p.out = false; p.slot = null; }
    for (const exact of [true, false])
      for (const w of want) {
        if (w.done) continue;
        const p = this.pieces.find(p => !p.square && p.type === w.type && p.white === w.white && (exact ? p.home === w.square : true));
        if (p) { p.square = w.square; w.done = true; }
      }
    for (const p of this.pieces) {
      if (p.square) this.put(p, this.loose([...squareXY(p.square), TOP]));
      else if (p.spare) this.put(p, p.pos);
      else { p.out = true; this.put(p, p.white ? this.traySlot() : this.sideSlot(), true); }
    }
  }

  on(square) { return this.pieces.find(p => p.square === square); }
  position(p) { const i = p.body * 3; return Array.from(this.d.xpos.slice(i, i + 3)); }
  tilt(p) { return Math.acos(Math.min(1, this.d.xmat[p.body * 9 + 8])) * 180 / Math.PI; }

  put(p, [x, y, z], out = false) {
    const h = Math.SQRT1_2;
    this.d.qpos.set([x, y, z, h, 0, 0, p.white ? h : -h], p.q);
    this.d.qvel.fill(0, p.v, p.v + 6);
    if (out) p.slot = [x, y, z];
  }

  // ロボットが取った駒の置き場。腕に近い方から使う
  traySlot() {
    for (let row = 0; row < 6; row++)
      for (const x of [0.120, -0.120, 0.142, -0.142]) {
        const s = [x, (3.5 - row) * SQ, TOP];
        if (!this.pieces.some(p => p.out && p.slot && Math.hypot(p.slot[0] - s[0], p.slot[1] - s[1]) < 0.01)) return s;
      }
    throw new Error("取った駒の置き場がいっぱいです");
  }

  // 人が取った駒の置き場(手前の机の上)
  sideSlot() {
    for (let i = 0; i < 24; i++) {
      const s = [(i % 8 - 3.5) * SQ, -0.135 - Math.floor(i / 8) * SQ, 0];
      if (!this.pieces.some(p => p.out && p.slot && Math.hypot(p.slot[0] - s[0], p.slot[1] - s[1]) < 0.01)) return s;
    }
  }

  toRobot([x, y]) { return [this.baseY - y, x]; }

  // 上カメラで撮り、盤上の駒の位置を覚える
  observe(on) {
    const at = this.eyes.look(on);
    this.scene = on;
    this.belief = new Map(on.map(({ piece, square }, i) => [piece, at[i] ?? squareXY(square)]));
    return at;
  }

  // ロボットが思っている駒の位置。盤上はカメラ、盤の外は自分や人が置いた場所
  believed(p) { return this.belief.get(p) ?? p.slot ?? (p.spare ? p.pos : squareXY(p.square)); }

  neighbours(p, xy) {
    const [cx, cy] = this.toRobot(xy);
    return this.pieces.filter(o => o !== p).map(o => {
      const [x, y] = this.toRobot(this.believed(o));
      return [x - cx, y - cy, this.model.pieces[o.type].radius];
    }).filter(([x, y]) => Math.hypot(x, y) < 0.05);
  }

  // 1つの駒をつかんで置く動作を予約する。removedは、置くときにはもう無い駒
  robotMove(p, to, note, done) {
    this.queue.push({ start: () => this.planMove(p, to, note, done) });
  }

  // つかみ損ねたら、腕をどけて上カメラで見直し、もう一度つかむ。3回だめか、駒が見つからなければ人に頼む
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
        return [{ label: "上カメラで見直しています", time: 0.6 }];
      }
    });
    this.queue.unshift(...again);
  }

  placed(p, to) {
    this.belief.set(p, to);
    this.scene = this.scene.filter(o => o.piece !== p);
    if (p.square) this.scene.push({ piece: p, type: p.type, white: p.white, square: p.square });
  }

  // いまの指先からgoalまで動く。まっすぐだと土台に近すぎて通れないときは、盤の中央の上を回る
  travel(goal, yaw, speed) {
    const { tip, last } = this;
    let paths;
    try { paths = [this.arm.line(tip, goal, this.yaw, yaw, speed, last)]; } catch {
      const via = [0.235, 0, Math.max(tip[2], goal[2])], first = this.arm.line(tip, via, this.yaw, yaw, speed, last);
      paths = [first, this.arm.line(via, goal, yaw, yaw, speed, first.end[5])];
    }
    this.tip = [...goal]; this.yaw = yaw; this.last = paths.at(-1).end[5];
    return paths;
  }

  planMove(p, to, note, done, tries = 1) {
    const { tip, yaw, last } = this;
    try { return this.planGrip(p, to, note, done, tries); } catch (e) {   // 指が入らない、届かないときは人に頼む
      Object.assign(this, { tip, yaw, last });
      return [{ label: e.message, time: 0.3, end: () => this.retry(p, to, note, done, 3) }];
    }
  }

  planGrip(p, to, note, done, tries) {
    const from = this.believed(p), name = LABEL[p.type], d = this.model.pieces[p.type];
    const a = chooseGrip(p.type === "knight", d.radius, [...this.neighbours(p, from), ...this.neighbours(p, to)]);
    if (a.clear < 0) throw new Error(`${name}の周りに指が入りません`);
    const hold = HOLD_Z[p.type] ?? 0.010, over = 0.049 + CLEAR + hold;
    // 盤の上面をz=0とする指先の高さを、ロボット座標に直す
    const at = (xy, h) => [...this.toRobot(xy), TOP + h];
    // 指の向きは180度対称。いまの向きに近い方へ回す
    let yaw = a.yaw;
    while (yaw - this.yaw > Math.PI / 2) yaw -= Math.PI;
    while (yaw - this.yaw < -Math.PI / 2) yaw += Math.PI;
    const steps = [], go = (label, goal, speed = SPEED) => {
      const paths = this.travel(goal, yaw, speed);
      paths.forEach((path, i) => steps.push({ label, path, time: path.time + (i === paths.length - 1 ? 0.12 : 0) }));
      return { tip: this.tip, yaw: this.yaw, last: this.last };
    };
    const grip = (label, open) => steps.push({ label, open, time: CLOSE + 0.15 });
    grip("指を開いています", a.open);
    go(`${note}の上へ動いています`, at(from, over));
    steps.push({ label: "横カメラで、つかむ前を撮っています", time: 0.1, end: () => this.eyes.before(this.tipNow()) });
    const low = this.fault ? d.height + 0.004 : hold;          // faultは試験用。手を下ろしきらず、駒の上で空振りする
    this.fault = false;
    go(`${note}に手を下ろしています`, at(from, low), SPEED * 0.6);
    grip(`${note}をつかんでいます`, 0);
    const lifted = go(`${note}を持ち上げています`, at(from, over), SPEED * 0.6);
    steps.push({
      label: "横カメラで、つかめたか確かめています", time: 0.3, end: () => {
        const held = this.eyes.held(this.tipNow(), p);
        this.onEvent?.(held ? "held" : "missed", p);
        if (held) return;
        Object.assign(this, lifted);                           // 運ぶ予定を取り消し、いまの姿勢から続ける
        this.retry(p, to, note, done, tries);
      }
    });
    go(`${note}を運んでいます`, at(to, over));
    go(`${note}を置いています`, at(to, hold + 0.0005), SPEED * 0.6);
    grip(`${note}を放しています`, a.open);
    go("手を上げています", at(to, over), SPEED * 0.8);
    steps.push({ label: "手を上げています", time: 0.1, end: () => { this.placed(p, to); done?.(this.report(p, to)); } });
    return steps;
  }

  report(p, to) {
    const [x, y, z] = this.position(p), error = Math.hypot(x - to[0], y - to[1]) * 1e3, tilt = this.tilt(p);
    return { piece: p, error, tilt, ok: error < 4 && tilt < 3 && Math.abs(z - to[2]) < 0.002 };
  }

  // いまの指先の位置(世界座標)。関節の角度だけからわかる
  tipNow() {
    const b = this.links[7], z = [2, 5, 8].map(i => this.d.xmat[b * 9 + i]);
    return z.map((v, i) => this.d.xpos[b * 3 + i] + v * this.model.ik.tip);
  }

  goHome(queue = this.queue) {
    queue.push({
      start: () => {
        return this.travel(HOME, 0, SPEED).map(path => ({ label: "元の位置へ戻っています", path, time: path.time }));
      }
    });
  }

  then(action) { this.queue.push({ start: () => [{ label: "", time: 0, end: action }] }); }

  // 人の手の代わりに、駒を持ち上げて動かす(物理ではなく位置を直接動かす)
  handMove(p, to, time, done) {
    this.hands.push({ p, from: this.position(p), to, time, t: 0, done });
  }

  get busy() { return this.queue.length > 0 || this.hands.length > 0; }
  get label() { return this.steps?.[0]?.label ?? ""; }

  step() {
    const dt = 0.002;
    const h = this.hands[0];
    if (h) {
      h.t += dt;
      const u = Math.min(1, h.t / h.time), ease = v => { v = Math.max(0, Math.min(1, v)); return 3 * v * v - 2 * v ** 3; };
      const s = ease((u - 0.25) / 0.5), up = 0.08 * (ease(u / 0.25) - ease((u - 0.75) / 0.25));   // 真上に上げてから運ぶ
      this.put(h.p, [h.from[0] + (h.to[0] - h.from[0]) * s, h.from[1] + (h.to[1] - h.from[1]) * s,
        h.from[2] + (h.to[2] - h.from[2]) * s + up]);
      if (u === 1) { this.hands.shift(); h.done?.(); }
    }
    if (this.queue.length && !this.hands.length) {
      if (!this.steps) { this.steps = this.queue[0].start(); this.t = 0; }
      const s = this.steps[0];
      if (s.path) s.path.at(this.t).forEach((v, i) => { this.d.ctrl[i] = v; });
      if (s.open !== undefined) {                               // 指は一気に閉じず、少しずつ動かす
        if (this.t === 0) this.wasOpen = this.d.ctrl[6];
        this.d.ctrl[6] = this.wasOpen + (s.open - this.wasOpen) * Math.min(1, this.t / CLOSE);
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

  clear() { this.queue = []; this.steps = null; this.hands = []; }
}

// chess.jsの指し手を、駒の動きに分解して実行する。robot=trueならロボット、falseなら人の手
export function playMove(sim, move, robot, onPlaced) {
  const on = sim.pieces.filter(p => p.square).map(p => ({ piece: p, type: p.type, white: p.white, square: p.square }));
  const piece = sim.on(move.from), taken = move.isEnPassant?.() ? sim.on(move.to[0] + move.from[1]) : move.captured && sim.on(move.to);
  const spot = s => [...squareXY(s), TOP];
  const jobs = [];
  if (taken) {
    taken.square = null;
    jobs.push([taken, () => { const s = robot ? sim.traySlot() : sim.sideSlot(); taken.out = true; taken.slot = s; return s; }, `取る${LABEL[taken.type]}`]);
  }
  jobs.push([piece, () => spot(move.to), LABEL[piece.type]]);
  piece.square = move.to;
  if (move.flags.includes("k") || move.flags.includes("q")) {
    const king = move.flags.includes("k"), rook = sim.on((king ? "h" : "a") + move.from[1]), to = (king ? "f" : "d") + move.from[1];
    rook.square = to;
    jobs.push([rook, () => spot(to), LABEL.rook]);
  }
  if (robot) sim.queue.push({ start: () => { sim.observe(on); return [{ label: "上カメラで駒の位置を調べています", time: 0.6 }]; } });
  for (const [p, to, note] of jobs) {
    if (robot) sim.robotMove(p, to(), note, r => onPlaced?.(r));
    else sim.handMove(p, p.square ? sim.loose(to()) : to(), 0.9);
  }
  if (robot) {
    sim.goHome();
    // 最後に上カメラで、盤上の駒がすべて正しいマスにあるか確かめる。直したら、直った後の盤ももう一度見る
    const verify = left => ({
      start: () => {
        const scene = sim.scene, at = sim.observe(scene);
        const wrong = scene.filter((o, i) => { const [x, y] = squareXY(o.square); return !at[i] || Math.hypot(at[i][0] - x, at[i][1] - y) > 0.004; });
        // 人が直すときは、途中で落ちた「取った駒」も先に片付ける
        if (wrong.length) for (const p of sim.pieces) if (p.out && p.slot && (sim.tilt(p) > 3 || Math.hypot(...sim.position(p).map((v, i) => v - p.slot[i])) > 0.004)) sim.handMove(p, p.slot, 0.6);
        for (const o of wrong) { sim.onEvent?.("moved", o.piece); sim.handMove(o.piece, spot(o.square), 0.9); }
        if (wrong.length && left) sim.queue.splice(1, 0, verify(left - 1));
        return [{ label: "上カメラで、盤を確かめています", time: 0.4 }];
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
      q.square = move.to; q.out = false; q.slot = null;
      piece.square = null; piece.out = true;
      sim.put(q, spot(move.to));
      sim.put(piece, old, true);
    };
    if (robot) sim.then(swap); else sim.hands[sim.hands.length - 1].done = swap;
  }
}
