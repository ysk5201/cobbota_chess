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
    if (options.black) await page.addInitScript(() => localStorage.setItem("cobotta-color", "b"));
    await page.addInitScript(fen => {
      if (localStorage.getItem("cobotta-speed")) return;
      localStorage.setItem("cobotta-speed", "5");
      if (fen) localStorage.setItem("cobotta-pgn", `[SetUp "1"]\n[FEN "${fen}"]\n\n*`);
    }, fen);
    await page.goto(url + "#test");
    await page.waitForSelector("#load", { state: "detached", timeout: 60000 });
    // 席からの視点で、マスの画面上の位置を求めて押す
    const press = async (s, z = 0.018) => {
      if (options.black) s = "hgfedcba"["abcdefgh".indexOf(s[0])] + (9 - s[1]);
      const [x, y] = await page.evaluate(async ([s, z]) => {
        const T = await import("three"), r = document.getElementById("view").getBoundingClientRect();
        const c = new T.PerspectiveCamera(36, r.width / r.height, 0.02, 6), t = new T.Vector3(0, 0.03, 0.03);
        c.up.set(0, 0, 1);
        c.position.set(0, -0.53, 0.8).sub(t).multiplyScalar(Math.max(1, 0.9 / c.aspect)).add(t);
        c.lookAt(t); c.updateMatrixWorld();
        const p = new T.Vector3(("abcdefgh".indexOf(s[0]) - 3.5) * 0.034, (s[1] - 4.5) * 0.034, z).project(c);
        return [r.left + (p.x + 1) / 2 * r.width, r.top + (1 - p.y) / 2 * r.height];
      }, [s, z]);
      if (options.hasTouch) await page.touchscreen.tap(x, y); else await page.mouse.click(x, y);
    };
    const ready = () => page.waitForFunction(() => /あなたの番|チェックされて|勝ち|引き分け/.test(document.getElementById("turn").textContent), null, { timeout: 150000 });
    const move = async (a, b) => { await press(a); await press(b, 0.002); try { await page.waitForFunction(() => !/あなたの番|チェックされて/.test(document.getElementById("turn").textContent), null, { timeout: 5000 }); } catch { if (out) await page.screenshot({ path: `${out}/fail-${a}${b}.png` }); throw new Error(`${a}→${b} が指せない: ${await text("doing")} ${await text("moves")}`); } };
    const text = id => page.textContent("#" + id);
    const done = async name => { if (out) await page.screenshot({ path: `${out}/${name}.png` }); assert.deepEqual(errors, []); console.log("合格", name, await text("moves"), await text("count"), await text("error")); await context.close(); };
    return { page, errors, context, press, move, ready, text, done };
  };
  const desk = { viewport: { width: 1200, height: 720 } }, phone = { viewport: { width: 390, height: 780 }, hasTouch: true, colorScheme: "dark" };
  const tests = {
    async マウスと待った(t = open(desk)) {
      t = await t; await t.press("e2", 0.002); assert.match(await t.text("doing"), /ポーンの行き先/); await t.press("e4", 0.002); await t.ready(); await t.move("g1", "f3"); await t.ready();
      assert.match(await t.text("moves"), /2\.Nf3\S+/);
      await t.page.click("#undo"); await t.ready(); assert.doesNotMatch(await t.text("moves"), /Nf3/);
      await t.move("d2", "d4"); await t.page.waitForFunction(() => /運んで|つかんで|上へ動いて/.test(document.getElementById("doing").textContent), null, { timeout: 60000 });
      await t.page.click("#undo"); await t.ready(); assert.doesNotMatch(await t.text("moves"), /d4/);   // ロボットが動いている途中の待った
      await t.page.reload(); await t.page.waitForSelector("#load", { state: "detached" }); assert.match(await t.text("moves"), /1\.e4/);
      await t.done("desk");
    },
    async 空振りからの立て直し(t = open({ viewport: { width: 1200, height: 1250 } })) {
      t = await t; await t.page.click("#fault"); await t.move("d2", "d4"); await t.ready();
      assert.match(await t.text("again"), /つかみ直し1回/); assert.match(await t.text("grip"), /つかめています/); assert.equal(await t.text("count"), "1個");
      assert.equal(await t.page.getAttribute("#fault", "aria-pressed"), "false"); await t.done("regrip");
    },
    async 手を残す(t = open(desk)) {
      t = await t; await t.page.click('#light [data-v="evening"]'); await t.page.click("#rest"); await t.move("e2", "e4");
      await t.page.waitForFunction(() => /手が離れるのを待って/.test(document.getElementById("doing").textContent), null, { timeout: 30000 });
      await t.page.waitForSelector("#ask", { timeout: 60000 }); assert.match(await t.text("doubt"), /手か物/); await t.page.waitForTimeout(3000); assert.equal(await t.text("moves"), "1.?");   // どかなければ、聞きながら待つ
      if (out) await t.page.screenshot({ path: `${out}/hand.png` });
      await t.page.click("#rest"); await t.ready(); assert.match(await t.text("moves"), /1\.e4\S+/); assert.match(await t.text("read"), /e4と読み取りました/); assert(!await t.page.isVisible("#ask")); await t.done("rest");
    },
    // 駒を境目に置いて読み取れなくし、答え方ごとに試す
    async 聞いて続ける(t = open(desk)) {
      t = await t;
      await t.page.click("#sloppy"); await t.move("e2", "e4"); await t.page.waitForSelector("#ask", { timeout: 60000 }); assert.equal(await t.page.getAttribute("#sloppy", "aria-pressed"), "false"); assert.match(await t.text("turn"), /どの手を/); if (out) await t.page.screenshot({ path: `${out}/ask.png` });
      await t.page.waitForTimeout(3000); assert.equal(await t.text("moves"), "1.?"); assert.equal(await t.text("count"), "0個");       // 答えるまで動かない
      await t.page.click("#likely button:has-text('e2のポーンをe4へ')"); assert(!await t.page.isVisible("#ask")); await t.ready(); assert.match(await t.text("moves"), /1\.e4\S+/); assert.notEqual(await t.text("count"), "0個");
      await t.done("ask-end");
    },
    async 聞いて置き直す(t = open(desk)) {
      t = await t;
      const lost = async () => { await t.page.click("#sloppy"); await t.move("d2", "d3"); await t.page.waitForSelector("#ask", { timeout: 60000 }); };
      await lost(); await t.page.click("#takeback"); await t.ready(); assert.equal(await t.text("moves"), ""); assert(!await t.page.isVisible("#ask"));
      await lost(); await t.page.click("#retake"); await t.ready(); assert.match(await t.text("moves"), /1\.d3\S+/); assert.match(await t.text("read"), /d3と読み取りました/);
      await t.done("ask-retake");
    },
    async 聞いて違う手(t = open(phone)) {
      t = await t; await t.page.click("#sloppy"); await t.move("d2", "d4"); await t.page.waitForSelector("#ask", { timeout: 60000 });
      assert(await t.page.evaluate(() => document.documentElement.scrollWidth <= innerWidth), "横にはみ出す"); if (out) await t.page.screenshot({ path: `${out}/ask-phone.png` });
      assert(await t.page.isDisabled("#other")); await t.page.selectOption("#others", "a3"); await t.page.click("#other"); await t.ready(); assert.match(await t.text("moves"), /1\.a3\S+/); await t.done("ask-other");
    },
    // 読み間違えたとき、「ちがう」を押した場合と、押さなかった場合
    async ちがうと言う(t = open(desk)) {
      t = await t; await t.page.click("#mishear"); await t.move("e2", "e4"); await t.page.waitForSelector("#heard", { timeout: 60000 });
      const said = await t.page.evaluate(() => { const s = document.getElementById("said").textContent; document.getElementById("deny").click(); return s; });   // 描画が遅い環境でも、3秒以内に押す
      assert.doesNotMatch(said, /e2のポーンをe4へ/); assert(!await t.page.isVisible("#heard")); assert.match(await t.text("doubt"), /ではなかった/); assert.equal(await t.text("moves"), "1.?");
      assert.doesNotMatch(await t.text("likely"), new RegExp(said)); await t.page.waitForTimeout(4000); assert.equal(await t.text("moves"), "1.?");
      await t.page.click("#likely button:has-text('e2のポーンをe4へ')"); await t.ready(); assert.match(await t.text("moves"), /1\.e4\S+/); await t.done("deny");
    },
    async ちがうと言わない(t = open(phone)) {
      t = await t; await t.page.click("#mishear"); await t.move("d2", "d4"); await t.page.waitForSelector("#heard", { timeout: 60000 }); if (out) await t.page.screenshot({ path: `${out}/heard-phone.png` });
      await t.page.waitForSelector("#ask", { timeout: 60000 }); assert.match(await t.text("doubt"), /実機では気づかず/);
      await t.page.click("#takeback"); await t.ready(); await t.move("d2", "d4"); await t.page.waitForSelector("#heard", { timeout: 60000 }); assert.equal(await t.text("said"), "d2のポーンをd4へ");
      await t.page.evaluate(() => document.getElementById("deny").click()); await t.page.click("#retake"); await t.page.waitForSelector("#heard", { timeout: 60000 }); const start = Date.now();   // 正しく読めていても、押せば止まる
      await t.page.waitForFunction(() => document.getElementById("heard").hidden); assert(Date.now() - start > 2500); await t.ready(); assert.match(await t.text("moves"), /1\.d4\S+/); await t.done("heard-end");
    },
    // 境目に置いた手を、読めたことにしないか。正しい手が候補の上位3つに入るか
    ...Object.fromEntries([1, 2].map(seed => [`境目${seed}`, async () => {
      const t = await open(desk);
      const r = await t.page.evaluate(async seed => {
        const { sim, read, camera } = window.robot, { playMove, seat } = await import("./sim.js"), { Chess } = await import("./vendor/chess.js");
        const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647, out = { n: 0, hand: 0, top: 0, said: [], out: [] }, end = performance.now() + 45000;
        while (performance.now() < end) {
          const game = new Chess(); for (let i = Math.floor(random() * 30) * 2; i > 0 && !game.isGameOver(); i--) { const a = game.moves().filter(m => !m.includes("=")); if (!a.length) break; game.move(a[Math.floor(random() * a.length)]); }
          seat.white = game.turn() === "w"; camera.light(["day", "evening", "dim"][Math.floor(random() * 3)]); sim.reset(game.board()); camera.remember();
          const all = game.moves({ verbose: true }).filter(m => !m.promotion); if (!all.length) continue;
          const before = new Chess(game.fen()), m = game.move(all[Math.floor(random() * all.length)]); sim.sloppy = true;
          playMove(sim, m, false); if (sim.sloppy) continue;    // 隣がすべて埋まっていて、境目に置けなかった
          while (sim.busy) sim.step();
          const r = read(before); out.n++; if (r.hand) out.hand++; if (r.san) out.said.push(`${m.san}を${r.san}と判断 ${before.fen()}`);
          if (r.likely.slice(0, 3).includes(m.san)) out.top++; else out.out.push(`${m.san}は${r.likely.indexOf(m.san) + 1}番目`);
        }
        return out;
      }, seed * 911);
      console.log(`  境目${r.n}手: 読めたと判断${r.said.length}、手や物と判断${r.hand}、正しい手が上位3つ${r.top}`, r.said.slice(0, 4), r.out.slice(0, 8));
      assert.deepEqual([r.said, t.errors], [[], []]); console.log("合格 境目", seed); await t.context.close();
    }])),
    async 黒を持つ(t = open(desk)) {
      t = await t; await t.page.click('#color [data-v="b"]'); await t.ready();                    // まだ指していないので、すぐにロボットが白で指す
      assert.match(await t.text("moves"), /^1\.\S+$/); assert(await t.page.isDisabled("#undo")); assert.match(await t.text("doing"), /黒い駒/);
      const flip = s => "hgfedcba"["abcdefgh".indexOf(s[0])] + (9 - s[1]);
      await t.press(flip("g8")); assert.match(await t.text("doing"), /ナイトの行き先/); await t.press(flip("f6"), 0.002); await t.ready();
      assert.match(await t.text("moves"), /Nf6\s*2\.\S+/); assert.match(await t.text("read"), /Nf6と読み取りました/);
      if (out) await t.page.screenshot({ path: `${out}/black.png` });
      await t.page.click("#undo"); await t.page.waitForTimeout(500); assert.doesNotMatch(await t.text("moves"), /Nf6/); assert.match(await t.text("turn"), /あなたの番/);
      await t.page.reload(); await t.page.waitForSelector("#load", { state: "detached" }); assert.match(await t.text("doing"), /黒い駒/);
      await t.press(flip("e7")); await t.press(flip("e5"), 0.002); await t.page.click('#color [data-v="w"]'); assert.match(await t.text("doing"), /新しい対局/);
      await t.page.click("#new"); assert.match(await t.text("doing"), /白い駒/); assert.equal(await t.text("moves"), ""); await t.done("black-end");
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
      assert.match(await t.text("moves"), /a8=Q#/);
      assert(await t.page.isVisible("#result")); assert.equal(await t.text("how"), "チェックメイト"); assert.equal(await t.text("who"), "あなたの勝ち"); assert.match(await t.text("why"), /a8のクイーンが黒のキング/);
      await t.page.screenshot({ path: `${out ?? require("os").tmpdir()}/win.png` });
      await t.page.click("#close"); assert(!await t.page.isVisible("#result")); assert.match(await t.text("turn"), /あなたの勝ち/);
      await t.page.click("#undo"); await t.ready(); assert.match(await t.text("turn"), /あなたの番/); assert(!await t.page.isVisible("#result"));
      await t.move("a7", "a8"); await t.page.waitForSelector("#result", { timeout: 30000 });
      await t.page.reload(); await t.page.waitForSelector("#result", { timeout: 60000 });                    // 開き直しても結果が出る
      await t.page.click("#rematch"); await t.ready(); assert(!await t.page.isVisible("#result")); assert.equal(await t.text("moves"), ""); await t.done("mate");
    },
    // ロボットに詰まされる。ロボットは1手で詰む手を見つける
    async ロボットの勝ち(t = open(phone, "8/8/8/8/8/5k2/4q2P/7K w - - 0 1")) {
      t = await t; await t.move("h2", "h4"); await t.page.waitForSelector("#result", { timeout: 150000 });
      assert.equal(await t.text("how"), "チェックメイト"); assert.equal(await t.text("who"), "ロボットの勝ち"); assert.match(await t.text("moves"), /#/); await t.done("lose");
    },
    async 引き分け(t = open(desk, "7k/8/6K1/8/8/8/8/5Q2 w - - 0 1")) {
      t = await t; await t.move("f1", "f7"); await t.page.waitForSelector("#result", { timeout: 60000 });
      assert.equal(await t.text("who"), "引き分け"); assert.match(await t.text("why"), /ステイルメイト/); await t.done("draw");
    },
    async チェック中の表示(t = open(desk, "4k3/8/8/8/8/8/4r3/4K3 w - - 0 1")) {
      t = await t; assert.match(await t.text("turn"), /チェックされて/); assert(!await t.page.isVisible("#result")); await t.done("check");
    },
    // 本物のカメラ画像で位置を求めながら、ロボットに続けて指させる。配置の違う対局を並べて行う
    ...Object.fromEntries([1, 2, 3, 4].map(seed => [`カメラで対局${seed}`, async () => {
      const t = await open({ ...desk, colorScheme: seed === 2 ? "dark" : "light" });
      const r = await t.page.evaluate(async seed => {
        const { sim, camera } = window.robot, { playMove, squareXY, seat } = await import("./sim.js"), { Chess } = await import("./vendor/chess.js");
        const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647, game = new Chess(), out = { shots: 0, seen: 0, worst: 0, sum: 0, lost: 0, placed: 0, bad: [], off: 0, ms: 0, read: 0, readMs: 0, margin: 1e9, wrong: [], held: [0, 0], missed: [0, 0], change: { held: [], missed: [] }, events: {} };
        seat.white = seed % 154 !== 0; camera.light(["day", "evening", "dim"][seed / 77 % 3]); sim.reset(game.board()); camera.remember();
        const { look, held } = sim.eyes;
        sim.eyes.held = (tip, p) => {                            // カメラの把持確認の判定を、駒が本当に持ち上がっているかと比べる
          const said = held(tip, p), truth = sim.position(p)[2] > 0.05, k = truth ? "held" : "missed";
          out[k][1]++; if (said === truth) out[k][0]++;
          out.change[k].push(Math.round(camera.side.share));
          return said;
        };
        const event = sim.onEvent;
        sim.onEvent = (n, p) => { out.events[n] = (out.events[n] ?? 0) + 1; event(n, p); };
        sim.eyes.look = on => {
          const at = look(on);
          out.shots++; out.ms += camera.last.ms;
          at.forEach((p, i) => { if (!p) return out.lost++; const q = sim.position(on[i].piece), e = Math.hypot(p[0] - q[0], p[1] - q[1]) * 1e3; out.seen++; out.sum += e; if (e > out.worst) { out.worst = e; out.where = `${on[i].piece.id}@${on[i].square} 点${camera.last.found[i].score.toFixed(0)}/${camera.last.found[i].points}`; } });
          return at;
        };
        const end = performance.now() + 60000;
        while (!game.isGameOver() && performance.now() < end) {
          const human = (game.turn() === "w") === seat.white, before = new Chess(game.fen());
          if (human) { const r = window.robot.read(before); if (r.why !== "まだ指していません") out.wrong.push("指す前: " + JSON.stringify(r)); }
          const all = game.moves({ verbose: true }), rare = all.filter(m => m.captured), pool = rare.length && random() < 0.6 ? rare : all, m = game.move(pool[Math.floor(random() * pool.length)]);
          if (!human) sim.fault = random() < 0.5;
          playMove(sim, m, !human, r => { out.placed++; out.off = Math.max(out.off, r.error ?? 0); if (!r.ok) out.bad.push(m.san + " " + (r.error?.toFixed(1) ?? "箱の外")); });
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
      console.log(`  撮影${r.shots}回、駒${r.seen}個、位置の誤差 平均${(r.sum / r.seen).toFixed(2)} 最大${r.worst.toFixed(2)} mm(${r.where})、見失い${r.lost}、1枚${(r.ms / r.shots).toFixed(0)} ms、置いた駒${r.placed} 最大のずれ${r.off.toFixed(2)} mm`);
      if (process.env.CHANGE) console.log(JSON.stringify(r.change)); const low = Math.min(...r.change.held), high = Math.max(...r.change.missed);
      console.log(`  カメラの把持確認: 持てた${r.held[1]}回のうち正解${r.held[0]}、空振り${r.missed[1]}回のうち正解${r.missed[0]}、駒の色に変わった割合 持てた時の最小${low}% 空振りの最大${high}%、${JSON.stringify(r.events)}`);
      console.log(`  読み取り${r.read}手、間違い${r.wrong.length}、2番目の候補との差の最小${r.margin.toFixed(0)}、1手${(r.readMs / r.read).toFixed(0)} ms`, r.wrong.slice(0, 5));
      if (out) for (const k of [0, 1]) fs.writeFileSync(`${out}/photo${seed}-${k}.png`, Buffer.from((await t.page.evaluate(k => document.getElementById("photo" + k).toDataURL(), k)).split(",")[1], "base64"));
      assert.equal(r.held[0], r.held[1]); assert.equal(r.missed[0], r.missed[1]); assert.deepEqual(r.bad, []); assert.deepEqual(r.wrong, []); assert.equal(r.lost, 0); assert(r.worst < 2)/* 3 mmのずれまでは確実につかめる */; assert.deepEqual(t.errors, []); console.log("合格 カメラで対局", seed); await t.context.close();
    }])),
    // 動作を省いて配置だけを並べ、多くの局面で手の読み取りを試す。特殊な手を多めに選ぶ。予備の駒はクイーンだけなので、昇格もクイーンだけ
    ...Object.fromEntries([1, 2, 3].map(seed => [`読み取り${seed}`, async () => {
      const t = await open(desk);
      const r = await t.page.evaluate(async seed => {
        const { sim, read, camera } = window.robot, { squareXY, seat } = await import("./sim.js"), { Chess } = await import("./vendor/chess.js");
        const random = () => (seed = (seed * 48271) % 2147483647) / 2147483647, out = { n: 0, wrong: [], kinds: {}, low: [], cheat: 0, fooled: [], clear: 0, hands: 0, faint: 1e9, unseen: [] };
        // 駒の並べ方のずれを場所ごとに決め、指す前と後で、動かない駒が動かないようにする
        let salt = 0;
        sim.loose = ([x, y, z]) => { const a = Math.sin(x * 9137 + y * 7919 + salt) * 999, d = 0.003 * Math.abs(Math.sin(a * 3)); return [x + d * Math.cos(a), y + d * Math.sin(a), z]; };
        const show = board => { sim.reset(board); };
        const start = ["rnbqkbnr/pppppppp/8/8/8/8/PPPPPPPP/RNBQKBNR w KQkq - 0 1", "r3k2r/pPp2ppp/8/3pP3/3Pp3/8/PPP2PpP/R3K2R w KQkq d6 0 1", "2r1k3/1P1P4/8/2pP4/8/8/8/R3K2R w KQ c6 0 1"];
        const end = performance.now() + 45000;
        for (let g = 0; performance.now() < end; g++) {
          const game = new Chess(start[g % 3]), room = ["day", "evening", "dim"][Math.floor(random() * 3)];
          seat.white = random() < 0.5; camera.light(room); salt = random() * 100;
          for (let ply = 0; ply < 40 && !game.isGameOver() && performance.now() < end; ply++) {
            const all = game.moves({ verbose: true }).filter(m => !m.promotion || m.promotion === "q"), rare = all.filter(m => /[cekqp]/.test(m.flags)), pool = rare.length && random() < 0.6 ? rare : all, m = pool[Math.floor(random() * pool.length)];
            if ((m.color === "w") !== seat.white) { game.move(m); continue; }
            const before = new Chess(game.fen());
            show(game.board()); camera.remember();
            if (out.n % 2 === 0) {                                // 反則: 駒を1つ、行けないマスへ動かす
              show(game.board());
              const p = sim.on(m.from), empty = [..."abcdefgh"].flatMap(f => [..."12345678"].map(r => f + r)).filter(s => !game.get(s) && !all.some(a => a.from === m.from && a.to === s)), to = empty[Math.floor(random() * empty.length)];
              sim.put(p, [...squareXY(to), 0.002]); sim.mj.mj_forward(sim.m, sim.d);
              const r = read(before); out.cheat++;
              if (r.san) out.fooled.push(`${m.from}→${to}を${r.san}と判断 差${r.margin.toFixed(0)}`);
            }
            game.move(m); show(game.board());
            const r = read(before); out.n++; out.clear = Math.max(out.clear, r.strange);
            if (out.n % 3 === 0) {                              // 手が盤の上か、その手前に残っている
              sim.hand = [random() * 0.24 - 0.12, random() * 0.24 - 0.14, 0.02 + random() * 0.08];
              const h = read(before); out.hands++; out.faint = Math.min(out.faint, h.strange);
              if (h.san || !h.hand) out.unseen.push(`${room} ${sim.hand.map(v => v.toFixed(3))} ${h.strange} ${h.san}`);
              sim.hand = null;
            }
            for (const k of m.flags) out.kinds[k] = (out.kinds[k] ?? 0) + 1;
            if (r.san !== m.san) out.wrong.push(`${before.fen()} ${m.san}: ${JSON.stringify(r)}`);
            else if (r.margin < 20) out.low.push(m.san + " " + r.margin.toFixed(0));
          }
        }
        return out;
      }, seed * +(process.env.SEED ?? 131));
      console.log(`  読み取り${r.n}手 ${JSON.stringify(r.kinds)}、間違い${r.wrong.length}、反則${r.cheat}回のうち見逃し${r.fooled.length}、手が写った${r.hands}枚のうち見逃し${r.unseen.length}(変わった区画: 手なしの最大${r.clear}、手ありの最小${r.faint})`, r.unseen.slice(0, 4), r.wrong.slice(0, 4), r.fooled.slice(0, 4), r.low.slice(0, 8));
      assert.deepEqual([r.wrong, r.fooled, r.unseen, t.errors], [[], [], [], []]); console.log("合格 読み取り", seed); await t.context.close();
    }])),
  };
  const results = await Promise.allSettled(Object.entries(tests).filter(([n]) => !process.argv[3] || n.includes(process.argv[3])).map(async ([n, f]) => { try { await f(); } catch (e) { console.log("失敗", n, e.message); throw e; } }));
  await browser.close(); server.close();
  process.exit(results.some(r => r.status === "rejected") ? 1 : 0);
})();
