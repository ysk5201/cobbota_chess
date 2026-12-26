// 小さなチェスAI(Web Worker)。駒の価値と位置だけを見るアルファベータ探索。
import { Chess } from "./vendor/chess.js";

const VALUE = { p: 100, n: 320, b: 330, r: 500, q: 900, k: 0 };
// 中央に近いほど、ポーンは進むほど高く評価する
const place = (type, white, file, rank) => {
  const ahead = white ? rank : 7 - rank, centre = 3.5 - Math.max(Math.abs(file - 3.5), Math.abs(rank - 3.5));
  if (type === "p") return ahead * 6 + (file > 1 && file < 6 ? ahead * 5 : 0);
  if (type === "n") return centre * 14;
  if (type === "b") return centre * 8;
  if (type === "q") return centre * 3;
  if (type === "k") return -ahead * 12 + (Math.abs(file - 3.5) > 2 ? 15 : 0);
  return ahead === 6 ? 20 : 0;
};
const evaluate = g => {
  let s = 0;
  g.board().forEach((row, r) => row.forEach((c, f) => {
    if (c) s += (c.color === "w" ? 1 : -1) * (VALUE[c.type] + place(c.type, c.color === "w", f, 7 - r));
  }));
  return g.turn() === "w" ? s : -s;
};
const gain = m => (m.captured ? 10 * VALUE[m.captured] - VALUE[m.piece] : 0) + (m.promotion ? 9000 : 0);
let deadline = 0;

function search(g, depth, alpha, beta, ply) {
  if (Date.now() > deadline) throw "time";
  let moves = g.moves({ verbose: true });
  if (!moves.length) return g.isCheck() ? -100000 + ply : 0;
  if (g.isInsufficientMaterial() || g.isThreefoldRepetition()) return 0;
  if (depth <= 0) {                                            // 取り合いが落ち着くまで読む
    const stand = evaluate(g);
    if (stand >= beta || depth < -3) return stand;
    alpha = Math.max(alpha, stand);
    moves = moves.filter(m => m.captured || m.promotion);
    if (!moves.length) return stand;
  }
  moves.sort((a, b) => gain(b) - gain(a));
  for (const m of moves) {
    g.move(m);
    let v;
    try { v = -search(g, depth - 1, -beta, -alpha, ply + 1); } finally { g.undo(); }
    if (v >= beta) return v;
    alpha = Math.max(alpha, v);
  }
  return alpha;
}

export function think(pgn, level) {
  const g = new Chess();
  g.loadPgn(pgn);
  let order = g.moves({ verbose: true }).filter(m => !m.promotion || m.promotion === "q").map(m => ({ m, v: gain(m) + Math.random() }));
  deadline = Date.now() + (level === "easy" ? 300 : 1500);
  try {
    for (let depth = 1; depth <= (level === "easy" ? 1 : 5); depth++) {
      order.sort((a, b) => b.v - a.v);
      const next = [];
      let alpha = -1e9;
      for (const { m } of order) {
        g.move(m);
        let v;
        try { v = -search(g, depth - 1, -1e9, level === "easy" ? 1e9 : -alpha + 1, 1); } finally { g.undo(); }
        alpha = Math.max(alpha, v);
        next.push({ m, v: v + Math.random() * (level === "easy" ? 90 : 0.5) });
      }
      order = next;
      if (alpha > 90000) break;
    }
  } catch (e) { if (e !== "time") throw e; }
  order.sort((a, b) => b.v - a.v);
  return order[0].m.san;
}

if (typeof WorkerGlobalScope !== "undefined")
  self.onmessage = e => self.postMessage(think(e.data.pgn, e.data.level));
