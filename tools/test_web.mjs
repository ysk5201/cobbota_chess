// 環境変数 FAULTS=1 で、空振りと、カメラの大きな読み違い(5 mm)をわざと起こし、立て直せるかを試す。
// 体験ページの物理を画面なしで試す。使い方: node tools/test_web.mjs [対局数] [乱数の種] [1局の手数]
import { readFileSync } from "node:fs";
import assert from "node:assert";
import load from "../docs/vendor/mujoco.js";
import { Chess } from "../docs/vendor/chess.js";
import { Arm, SOFT } from "../docs/robot.js";
import { Sim, playMove, squareXY, seat, SQ, TOP } from "../docs/sim.js";

seat.white = process.env.ROBOT !== "white";                     // ROBOT=white でロボットが白を持つ
const read = p => readFileSync(new URL(p, import.meta.url));
const model = JSON.parse(read("../docs/models/models.json"));
const arm = new Arm(model);
for (const c of JSON.parse(read("ik_cases.json"))) {
  // Python版が求めた関節角にすると指先がそこへ行き、こちらの逆運動学も同じ所へ行く
  if (arm.margin(c.q) < 0) continue;                            // ソフトリミットの外は使わない
  for (const q of [c.q, arm.ik(c.p)]) assert(q && Math.hypot(...arm.forward(q).p.map((v, i) => v - c.p[i])) < 1e-6, `逆運動学がPython版と違う: ${c.p} ${q}`);
}

const games = +(process.argv[2] ?? 2);
let seed = +(process.argv[3] ?? 1);
const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647;
const mj = await load();
// カメラの代わりに、本当の位置へ測定誤差(標準偏差0.5 mm)を加えて渡す。画像処理そのものは test_page.cjs で試す
const noise = () => Math.sqrt(-2 * Math.log(random())) * Math.cos(2 * Math.PI * random()) * 0.0005;
const sim = new Sim(mj, model, {
  look: on => {
    const a = random() * 2 * Math.PI, off = sim.misread ? [0.005 * Math.cos(a), 0.005 * Math.sin(a)] : [0, 0];
    sim.misread = false;
    return on.map(({ piece }) => sim.tilt(piece) > 10 ? null : sim.position(piece).slice(0, 2).map((v, i) => v + noise() + off[i]));
  },
  before() {}, held: (tip, p) => sim.position(p)[2] > 0.05
}, random);
const events = {};
sim.onEvent = name => { events[name] = (events[name] ?? 0) + 1; };

// ROUTES=1/1: 物理は動かさず、すべてのマスから、すべてのマスと左右の箱への軌道が作れるかだけを調べる
if (process.env.ROUTES) {
  const [part, parts] = process.env.ROUTES.split("/").map(Number);   // 1/4 のように分けて、並べて実行できる
  const squares = [..."abcdefgh"].flatMap(f => [..."12345678"].map(r => f + r)), tilts = {};
  let n = 0, fail = [], home = sim.at;
  sim.pieces = [];
  // 指令の速度と加速度が上限の何%か、道筋が指先の直線から何mm外れるか、可動端まで何度か
  const most = { 速度: 0, 加速度: 0, 直線からのずれ: 0 }; let edge = 9;
  const inspect = route => {
    for (const k of ["above", "down", "up", "carry", "place", "away"]) for (const path of route[k].paths) {
      const h = 0.01, a = arm.forward(path.at(0)).p, b = arm.forward(path.end).p, len = Math.hypot(...b.map((v, j) => v - a[j]));
      for (let t = h; t < path.time; t += h) {
        const [x, y, z] = [t - h, t, t + h].map(path.at), tip = arm.forward(y).p;
        arm.joints.forEach((j, m) => {
          most.速度 = Math.max(most.速度, 100 * Math.abs(z[m] - x[m]) / (2 * h * j.vmax));
          most.加速度 = Math.max(most.加速度, 100 * Math.abs(z[m] - 2 * y[m] + x[m]) / (h * h * j.amax));
        });
        edge = Math.min(edge, arm.margin(y) + SOFT.edge);
        if (len > 0.001) { const u = tip.reduce((q, v, j) => q + (v - a[j]) * (b[j] - a[j]), 0) / len ** 2; most.直線からのずれ = Math.max(most.直線からのずれ, 1e3 * Math.hypot(...tip.map((v, j) => v - a[j] - u * (b[j] - a[j])))); }
      }
    }
  };
  for (const a of squares.filter((s, i) => i % (parts || 1) === part - 1)) {
    const to = [...squares.filter(b => b !== a).map(b => ({ name: b, at: [...squareXY(b), TOP] })), { name: "箱0", at: sim.traySlot(0) }, { name: "箱1", at: sim.traySlot(1) }];
    for (const b of to) for (const type of ["queen", "knight"]) {
      const jump = Math.abs(a.charCodeAt(0) - b.name.charCodeAt(0)) * Math.abs(a[1] - b.name[1]) === 2;
      if (type === "knight" && b.at[2] === TOP && !jump) continue;
      sim.at = home; n++;
      // 置いてある位置のずれも含めて試す
      try { const route = sim.chooseRoute({ type }, squareXY(a).map(v => v + (random() - 0.5) * 0.006), b.at), t = route.tilt; if (n % 6 === 0) inspect(route); const k = Math.round(Math.abs(t) * 57.3); tilts[k] = (tilts[k] ?? 0) + 1; }
      catch { fail.push(`${type} ${a}→${b.name}`); }
    }
  }
  console.log(`軌道 ${n}通り、作れない ${fail.length}`, fail.slice(0, 20), "手の傾き(度)ごとの数", tilts, `1つ${((performance.now()) / n).toFixed(1)} ms`);
  console.log(`  上限に対する最大: 速度${most.速度.toFixed(1)}%、加速度${most.加速度.toFixed(1)}%、直線からのずれ${most.直線からのずれ.toFixed(2)} mm、可動端まで${(edge * 57.2958).toFixed(2)}度`);
  assert(most.速度 <= SOFT.rate * 100 && most.加速度 <= SOFT.rate * 100 && edge >= SOFT.edge - 1e-3, "ソフトリミットを超えている");
  process.exit(fail.length ? 1 : 0);
}
// DENSE=1/1: 周りの8マスすべてに背の高い駒があっても、どのマスのどの駒にも指が入り、持ち上げて箱へ運べるか
if (process.env.DENSE) {
  const [part, parts] = process.env.DENSE.split("/").map(Number), fail = [];
  let n = 0, least = 1, home = sim.at;
  for (let k = part - 1; k < 64; k += parts) for (const wall of ["king", "queen", "rook"]) for (const type of Object.keys(model.pieces)) {
    const f = k % 8, r = k >> 3, xy = [(f - 3.5) * SQ, (r - 3.5) * SQ];
    sim.pieces = [-1, 0, 1].flatMap(a => [-1, 0, 1].map(b => [f + a, r + b])).filter(([a, b]) => (a !== f || b !== r) && a >= 0 && a < 8 && b >= 0 && b < 8)
      .map(([a, b]) => ({ type: wall, slot: [(a - 3.5) * SQ, (b - 3.5) * SQ] }));
    sim.at = home; n++;
    try { least = Math.min(least, sim.chooseRoute({ type }, xy, sim.traySlot(xy[0] < 0 ? 1 : 0)).clear); } catch (e) { fail.push(`${type}@${"abcdefgh"[f]}${r + 1} 周り${wall}: ${e.message}`); }
  }
  console.log(`密集 ${n}通り、つかめない ${fail.length}、すき間の最小 ${(least * 1e3).toFixed(2)} mm`, fail.slice(0, 12));
  process.exit(fail.length ? 1 : 0);
}
let spent = 0, moves = 0, placed = 0, bad = 0, worst = 0, steps = 0, longest = 0;
let deepest = 0;
const fingers = new Set(sim.links.slice(7)), owner = new Map(sim.pieces.map(p => [p.body, p.type])), deep = {};
// 指と駒のめり込み(mm)を記録する
const probe = () => {
  const all = sim.d.contact;
  for (let i = 0; i < sim.d.ncon; i++) {
    const c = all.get(i), a = sim.m.geom_bodyid[c.geom1], b = sim.m.geom_bodyid[c.geom2], type = owner.get(fingers.has(a) ? b : a);
    if (type && (fingers.has(a) || fingers.has(b))) { deep[type] = Math.max(deep[type] ?? 0, -c.dist * 1e3); deepest = Math.max(deepest, deep[type]); }
    c.delete?.();
  }
  all.delete?.();
};
// 指が、つかむ駒ではない駒に触れた回数
let touched = 0;
// 物理計算で実際に出た速さ(上限に対する%)。指は片側40 mm/s
const real = { 関節: 0, 指: 0 };
const nudge = () => {
  const all = sim.d.contact, mine = sim.queue.length && sim.moving?.body;
  for (let i = 0; i < sim.d.ncon; i++) {
    const c = all.get(i), a = sim.m.geom_bodyid[c.geom1], b = sim.m.geom_bodyid[c.geom2], o = fingers.has(a) ? b : fingers.has(b) ? a : -1;
    if (o === 0) events["触れた:盤か箱"] = (events["触れた:盤か箱"] ?? 0) + 1;
    if (owner.has(o) && o !== mine) { touched++; events["触れた:" + owner.get(o)] = (events["触れた:" + owner.get(o)] ?? 0) + 1; }
    c.delete?.();
  }
  all.delete?.();
};
// 読み違いをわざと入れるときは、直すかどうかの境目(5 mm)の判断に、測定誤差の分(1 mm)だけ幅がある
const limit = process.env.FAULTS ? 6 : 5;
const kinds = {}, start = performance.now();
for (let g = 0; g < games; g++) {
  const game = new Chess();
  sim.reset();
  for (let ply = 0; ply < (+process.argv[4] || 40) && !game.isGameOver(); ply++) {
    const all = game.moves({ verbose: true });
    // 取る手や特殊な手が多く出るよう、半分はそれらから選ぶ
    const rare = all.filter(m => m.captured || m.promotion || /[kq]/.test(m.flags));
    const pool = rare.length && random() < 0.5 ? rare : all;
    const move = pool[Math.floor(random() * pool.length)];
    game.move(move);
    const robot = (move.color === "w") !== seat.white;
    let n = 0;
    if (robot && process.env.FAULTS) { sim.fault = random() < 0.25; sim.misread = random() < 0.25; }
    try {
      playMove(sim, move, robot, r => {
        placed++;
        worst = Math.max(worst, r.error ?? 0);
        if (!r.ok && process.env.FAULTS) events.dropped = (events.dropped ?? 0) + 1;   // 途中で落とすのは想定内。手の終わりに盤が直っていればよい
        else if (!r.ok) { bad++; console.log(`  失敗 対局${g} ${ply} ${move.san} ${r.piece.id} 誤差${r.error?.toFixed(1)} 傾き${r.tilt?.toFixed(0)} ${sim.position(r.piece).map(v => v.toFixed(3))}`); }
      });
      while (sim.busy && n < 120000) { sim.step(); if (robot) { model.joints.forEach((j, k) => { real.関節 = Math.max(real.関節, 100 * Math.abs(sim.d.qvel[k]) / j.vmax); }); if (sim.steps?.[0]?.open !== undefined) real.指 = Math.max(real.指, 100 * Math.abs(sim.d.qvel[6]) / 0.04); }
        if (robot && ++n % 50 === 0) { probe(); nudge(); } else if (!robot) n++; }
    } catch (e) { bad++; console.log(`  例外 対局${g} ${ply} ${move.san}: ${e.message}`); break; }
    assert(!sim.busy, "動作が終わらない");
    if (robot) spent += n; steps += n;
    if (robot) { moves++; longest = Math.max(longest, n * 0.002); for (const k of move.flags) kinds[k] = (kinds[k] ?? 0) + 1; }
    // 盤上の全駒が、局面どおりのマスに立っているか
    const seen = game.board().flat().filter(Boolean);
    for (const c of seen) {
      const p = sim.on(c.square), [x, y] = squareXY(c.square);
      if (!p) { bad++; console.log("  駒がない", c.square); continue; }
      const [px, py] = sim.position(p), off = Math.hypot(px - x, py - y) * 1e3;
      if (off > limit || sim.tilt(p) > 3) { bad++; console.log(`  ずれ 対局${g} ${ply} ${move.san}: ${p.id}@${c.square} ${off.toFixed(1)}mm ${sim.tilt(p).toFixed(0)}度`); sim.put(p, [x, y, TOP]); }
    }
  }
}
if (deepest > 0.4 && !process.env.FAULTS) { bad++; console.log("  指が駒にめり込んでいる", deep); }
const wall = (performance.now() - start) / 1e3;
console.log(`種${process.argv[3] ?? 1}: ロボットの手 ${moves}、置いた駒 ${placed}、問題 ${bad}、最大のずれ ${worst.toFixed(2)} mm、指のめり込み ${deepest.toFixed(2)} mm、1手の平均 ${(spent * 0.002 / Math.max(1, moves)).toFixed(1)} 秒、最長 ${longest.toFixed(1)} 秒、実際の速さ 関節${real.関節.toFixed(0)}% 指${real.指.toFixed(0)}%、確認 ${JSON.stringify(events)}、種類 ${JSON.stringify(kinds)}、実時間の ${(steps * 0.002 / wall).toFixed(1)} 倍速`);
process.exit(bad ? 1 : 0);
