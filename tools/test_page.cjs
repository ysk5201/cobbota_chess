// 体験ページをブラウザで操作して試す。使い方: node tools/test_page.cjs [スクリーンショットの保存先] [試す項目]
const { chromium } = require("playwright"), http = require("http"), fs = require("fs"), path = require("path"), assert = require("assert");
const root = path.join(__dirname, "../docs"), out = process.argv[2];
const types = { html: "text/html", js: "text/javascript", wasm: "application/wasm", json: "application/json" };
const server = http.createServer((q, r) => {
  const f = path.join(root, q.url === "/" ? "index.html" : q.url.split("?")[0]);
  if (!fs.existsSync(f)) { r.writeHead(404); return r.end(); }
  r.writeHead(200, { "content-type": types[f.split(".").pop()] ?? "application/octet-stream" }); fs.createReadStream(f).pipe(r);
}).listen(0);

(async () => {
  const url = `http://localhost:${server.address().port}/`;
  const browser = await chromium.launch({ args: ["--use-gl=swiftshader", "--enable-webgl", "--ignore-gpu-blocklist"] });
  const open = async (options, fen) => {
    const context = await browser.newContext(options), page = await context.newPage(), errors = [];
    page.on("pageerror", e => errors.push(e.message));
    page.on("console", m => m.type() === "error" && !m.text().includes("ERR_") && errors.push(m.text()));
    await page.addInitScript(fen => {
      if (localStorage.getItem("cobotta-speed")) return;
      localStorage.setItem("cobotta-speed", "5");
      if (fen) localStorage.setItem("cobotta-pgn", `[SetUp "1"]\n[FEN "${fen}"]\n\n*`);
    }, fen);
    await page.goto(url + "#test");
    await page.waitForSelector("#load", { state: "detached", timeout: 60000 });
    // 席からの視点で、マスの画面上の位置を求めて押す
    const press = async (s, z = 0.036) => {
      const [x, y] = await page.evaluate(async ([s, z]) => {
        const T = await import("three"), r = document.getElementById("view").getBoundingClientRect();
        const c = new T.PerspectiveCamera(36, r.width / r.height, 0.02, 6), t = new T.Vector3(0, 0.03, 0.03);
        c.up.set(0, 0, 1);
        c.position.set(0, -0.35, 0.6).sub(t).multiplyScalar(Math.max(1, 0.9 / c.aspect)).add(t);
        c.lookAt(t); c.updateMatrixWorld();
        const p = new T.Vector3(("abcdefgh".indexOf(s[0]) - 3.5) * 0.022, (s[1] - 4.5) * 0.022, z).project(c);
        return [r.left + (p.x + 1) / 2 * r.width, r.top + (1 - p.y) / 2 * r.height];
      }, [s, z]);
      if (options.hasTouch) await page.touchscreen.tap(x, y); else await page.mouse.click(x, y);
    };
    const ready = () => page.waitForFunction(() => /あなたの番|チェックされて|勝ち|引き分け/.test(document.getElementById("turn").textContent), null, { timeout: 90000 });
    const move = async (a, b) => { await press(a); await press(b, 0.02); try { await page.waitForFunction(() => !/あなたの番|チェックされて/.test(document.getElementById("turn").textContent), null, { timeout: 5000 }); } catch { if (out) await page.screenshot({ path: `${out}/fail-${a}${b}.png` }); throw new Error(`${a}→${b} が指せない: ${await text("doing")} ${await text("moves")}`); } };
    const text = id => page.textContent("#" + id);
    const done = async name => { if (out) await page.screenshot({ path: `${out}/${name}.png` }); assert.deepEqual(errors, []); console.log("合格", name, await text("moves"), await text("count"), await text("error")); await context.close(); };
    return { page, errors, context, press, move, ready, text, done };
  };
  const desk = { viewport: { width: 1200, height: 720 } }, phone = { viewport: { width: 390, height: 780 }, hasTouch: true, colorScheme: "dark" };
  const tests = {
    async マウスと待った(t = open(desk)) {
      t = await t; await t.press("e2", 0.02); assert.match(await t.text("doing"), /ポーンの行き先/); await t.press("e4", 0.02); await t.ready(); await t.move("g1", "f3"); await t.ready();
      assert.match(await t.text("moves"), /2\.Nf3\S+/);
      await t.page.click("#undo"); await t.ready(); assert.doesNotMatch(await t.text("moves"), /Nf3/);
      await t.move("d2", "d4"); await t.page.waitForFunction(() => /運んで|つかんで/.test(document.getElementById("doing").textContent), null, { timeout: 60000 });
      await t.page.click("#undo"); await t.ready(); assert.doesNotMatch(await t.text("moves"), /d4/);   // ロボットが動いている途中の待った
      await t.page.reload(); await t.page.waitForSelector("#load", { state: "detached" }); assert.match(await t.text("moves"), /1\.e4/);
      await t.done("desk");
    },
    async 空振りからの立て直し(t = open({ viewport: { width: 1200, height: 1250 } })) {
      t = await t; await t.page.click("#fault"); await t.move("d2", "d4"); await t.ready();
      assert.match(await t.text("again"), /つかみ直し1回/); assert.match(await t.text("grip"), /つかめています/); assert.equal(await t.text("count"), "1個");
      assert.equal(await t.page.getAttribute("#fault", "aria-pressed"), "false"); await t.done("regrip");
    },
    async スマホ(t = open(phone)) {
      t = await t; await t.move("d2", "d4"); await t.ready(); await t.press("g1"); await t.page.waitForTimeout(300);
      assert.match(await t.text("doing"), /ナイトの行き先/);
      assert(await t.page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), "横にはみ出す"); await t.done("phone");
    },
    async キャスリングと取る手(t = open(desk, "r3k2r/8/8/3p4/4P3/8/8/R3K2R w KQkq - 0 1")) {
      t = await t; await t.move("e1", "g1"); await t.ready(); assert.match(await t.text("moves"), /O-O/); await t.done("castle");
    },
    async 昇格と詰み(t = open(desk, "7k/P7/6K1/8/8/8/8/8 w - - 0 1")) {
      t = await t; await t.move("a7", "a8"); await t.page.waitForFunction(() => document.getElementById("turn").textContent.includes("あなたの勝ち"), null, { timeout: 30000 });
      assert.match(await t.text("moves"), /a8=Q#/); await t.done("mate");
    },
    // 本物のカメラ画像で位置を求めながら、ロボットに続けて指させる。配置の違う対局を並べて行う
    ...Object.fromEntries([1, 2, 3].map(seed => [`カメラで対局${seed}`, async () => {
      const t = await open({ ...desk, colorScheme: seed === 2 ? "dark" : "light" });
      const r = await t.page.evaluate(async seed => {
        const { sim, camera } = window.robot, { playMove, squareXY } = await import("./sim.js"), { Chess } = await import("./vendor/chess.js");
        const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647, game = new Chess(), out = { shots: 0, seen: 0, worst: 0, sum: 0, lost: 0, placed: 0, bad: [], off: 0, ms: 0, read: 0, readMs: 0, margin: 1e9, wrong: [], held: [0, 0], missed: [0, 0], change: { held: [], missed: [] }, events: {} };
        sim.reset(game.board());
        const { look, held } = sim.eyes;
        sim.eyes.held = (tip, p) => {                            // 横カメラの判定を、駒が本当に持ち上がっているかと比べる
          const said = held(tip, p), truth = sim.position(p)[2] > 0.05, k = truth ? "held" : "missed";
          out[k][1]++; if (said === truth) out[k][0]++;
          out.change[k].push(Math.round(camera.side.change ?? 0));
          return said;
        };
        const event = sim.onEvent;
        sim.onEvent = (n, p) => { out.events[n] = (out.events[n] ?? 0) + 1; event(n, p); };
        sim.eyes.look = on => {
          const at = look(on);
          out.shots++; out.ms += camera.last.ms;
          at.forEach((p, i) => { if (!p) return out.lost++; const q = sim.position(on[i].piece), e = Math.hypot(p[0] - q[0], p[1] - q[1]) * 1e3; out.seen++; out.sum += e; out.worst = Math.max(out.worst, e); });
          return at;
        };
        const end = performance.now() + 60000;
        while (!game.isGameOver() && performance.now() < end) {
          const human = game.turn() === "w", before = new Chess(game.fen());
          if (human) { const r = window.robot.read(before); if (r.why !== "まだ指していません") out.wrong.push("指す前: " + JSON.stringify(r)); }
          const all = game.moves({ verbose: true }), rare = all.filter(m => m.captured), pool = rare.length && random() < 0.6 ? rare : all, m = game.move(pool[Math.floor(random() * pool.length)]);
          if (!human) sim.fault = random() < 0.4;
          playMove(sim, m, m.color === "b", r => { out.placed++; out.off = Math.max(out.off, r.error); if (!r.ok) out.bad.push(m.san + r.error.toFixed(1)); });
          while (sim.busy) sim.step();
          if (human) {
            const r = window.robot.read(before);
            out.read++; out.readMs += r.ms; out.margin = Math.min(out.margin, r.margin);
            if (r.san !== m.san) out.wrong.push(`${m.san}: ${JSON.stringify(r)}`);
          }
          for (const p of sim.pieces) if (p.square) { const [x, y] = squareXY(p.square), q = sim.position(p); if (Math.hypot(q[0] - x, q[1] - y) > 0.005 || sim.tilt(p) > 3) out.bad.push(m.san + " " + p.id); }
        }
        sim.eyes.look = look; sim.eyes.held = held;
        return out;
      }, seed * 77);
      console.log(`  撮影${r.shots}回、駒${r.seen}個、位置の誤差 平均${(r.sum / r.seen).toFixed(2)} 最大${r.worst.toFixed(2)} mm、見失い${r.lost}、1枚${(r.ms / r.shots).toFixed(0)} ms、置いた駒${r.placed} 最大のずれ${r.off.toFixed(2)} mm`);
      const low = Math.min(...r.change.held), high = Math.max(...r.change.missed);
      console.log(`  横カメラ: 持てた${r.held[1]}回のうち正解${r.held[0]}、空振り${r.missed[1]}回のうち正解${r.missed[0]}、画像の変化 持てた時の最小${low} 空振りの最大${high}、${JSON.stringify(r.events)}`);
      console.log(`  読み取り${r.read}手、間違い${r.wrong.length}、2番目の候補との差の最小${r.margin.toFixed(0)}、1手${(r.readMs / r.read).toFixed(0)} ms`, r.wrong.slice(0, 5));
      if (out) fs.writeFileSync(`${out}/side${seed}.png`, Buffer.from((await t.page.evaluate(() => document.getElementById("side").toDataURL())).split(",")[1], "base64"));
      if (out) fs.writeFileSync(`${out}/photo${seed}.png`, Buffer.from((await t.page.evaluate(() => document.getElementById("photo").toDataURL())).split(",")[1], "base64"));
      assert.equal(r.held[0], r.held[1]); assert.equal(r.missed[0], r.missed[1]); assert.deepEqual(r.bad, []); assert.deepEqual(r.wrong, []); assert.equal(r.lost, 0); assert(r.worst < 1.2); assert.deepEqual(t.errors, []); console.log("合格 カメラで対局", seed); await t.context.close();
    }])),
    // 動作を省いて配置だけを並べ、多くの局面で手の読み取りを試す。特殊な手を多めに選ぶ。予備の駒はクイーンだけなので、昇格もクイーンだけ
    ...Object.fromEntries([1, 2, 3].map(seed => [`読み取り${seed}`, async () => {
      const t = await open(desk);
      const r = await t.page.evaluate(async seed => {
        const { sim, read } = window.robot, { squareXY } = await import("./sim.js"), { Chess } = await import("./vendor/chess.js");
        const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647, out = { n: 0, wrong: [], kinds: {}, low: [], cheat: 0, fooled: [] };
        const show = board => { sim.reset(board); };
        const start = ["rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1", "r3k2r/pPp2ppp/8/3pP3/3Pp3/8/PPP2PpP/R3K2R w KQkq d6 0 1", "2r1k3/1P1P4/8/2pP4/8/8/8/R3K2R w KQ c6 0 1"];
        const end = performance.now() + 45000;
        for (let g = 0; performance.now() < end; g++) {
          const game = new Chess(start[g % 3]);
          for (let ply = 0; ply < 40 && !game.isGameOver() && performance.now() < end; ply++) {
            const all = game.moves({ verbose: true }).filter(m => !m.promotion || m.promotion === "q"), rare = all.filter(m => /[cekqp]/.test(m.flags)), pool = rare.length && random() < 0.6 ? rare : all, m = pool[Math.floor(random() * pool.length)];
            if (m.color === "b") { game.move(m); continue; }
            const before = new Chess(game.fen());
            if (ply % 4 === 0) {                                // 反則: 駒を1つ、行けないマスへ動かす
              show(game.board());
              const p = sim.on(m.from), empty = [..."abcdefgh"].flatMap(f => [..."12345678"].map(r => f + r)).filter(s => !game.get(s) && !all.some(a => a.from === m.from && a.to === s)), to = empty[Math.floor(random() * empty.length)];
              sim.put(p, [...squareXY(to), 0.02]); sim.mj.mj_forward(sim.m, sim.d);
              const r = read(before); out.cheat++;
              if (r.san) out.fooled.push(`${m.from}→${to}を${r.san}と判断 差${r.margin.toFixed(0)}`);
            }
            game.move(m); show(game.board());
            const r = read(before); out.n++;
            for (const k of m.flags) out.kinds[k] = (out.kinds[k] ?? 0) + 1;
            if (r.san !== m.san) out.wrong.push(`${before.fen()} ${m.san}: ${JSON.stringify(r)}`);
            else if (r.margin < 20) out.low.push(m.san + " " + r.margin.toFixed(0));
          }
        }
        return out;
      }, seed * +(process.env.SEED ?? 131));
      console.log(`  読み取り${r.n}手 ${JSON.stringify(r.kinds)}、間違い${r.wrong.length}、反則${r.cheat}回のうち見逃し${r.fooled.length}`, r.wrong.slice(0, 4), r.fooled.slice(0, 4), r.low.slice(0, 8));
      assert.deepEqual([r.wrong, r.fooled, t.errors], [[], [], []]); console.log("合格 読み取り", seed); await t.context.close();
    }])),
  };
  const results = await Promise.allSettled(Object.entries(tests).filter(([n]) => !process.argv[3] || n.includes(process.argv[3])).map(async ([n, f]) => { try { await f(); } catch (e) { console.log("失敗", n, e.message); throw e; } }));
  await browser.close(); server.close();
  process.exit(results.some(r => r.status === "rejected") ? 1 : 0);
})();
