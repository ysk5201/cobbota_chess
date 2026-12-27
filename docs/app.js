import * as THREE from "three";
import { OrbitControls } from "./vendor/OrbitControls.js";
import { Chess } from "./vendor/chess.js";
import { Sim, playMove, squareXY, SQ, TOP, BOX } from "./sim.js";
import { Eyes, slicesOf, CAMERA } from "./vision.js";

const $ = id => document.getElementById(id);
const store = { get(k) { try { return localStorage.getItem("cobotta-" + k); } catch { return null; } }, set(k, v) { try { localStorage.setItem("cobotta-" + k, v); } catch { /* 保存できなくても遊べる */ } } };

async function download(url, progress) {
  const res = await fetch(url);
  if (!res.ok) throw new Error(`${url}: ${res.status}`);
  const reader = res.body.getReader(), parts = [];
  let size = 0;
  for (;;) {
    const { done, value } = await reader.read();
    if (done) break;
    parts.push(value); size += value.length; progress(size);
  }
  const all = new Uint8Array(size);
  let at = 0;
  for (const p of parts) { all.set(p, at); at += p.length; }
  return all;
}

const got = {}, TOTAL = 7.5e6;
const track = k => n => { got[k] = n; $("bar").value = Math.min(1, Object.values(got).reduce((a, b) => a + b, 0) / TOTAL); };
try {
  const [wasm, bin, model, { default: loadMujoco }] = await Promise.all([
    download("vendor/mujoco.wasm", track("a")), download("models/models.bin", track("b")),
    fetch("models/models.json").then(r => r.json()), import("./vendor/mujoco.js")]);
  $("loadText").textContent = "ロボットを準備しています";
  const mj = await loadMujoco({ wasmBinary: wasm });
  let camera = null;
  const sim = new Sim(mj, model, { look: on => camera(on), before: tip => camera.before(tip), held: (tip, p) => camera.held(tip, p) });
  camera = start(sim, model, bin.buffer);
  if (location.hash === "#test") window.robot = { sim, camera, read: camera.read, view: camera.view };   // tools/test_page.cjs が答え合わせに使う
  $("load").remove();
} catch (e) {
  console.error(e);
  $("bar").remove();
  $("loadText").textContent = "読み込めませんでした。WebGLとWebAssemblyが使えるブラウザで開き直してください。";
}

function start(sim, model, bin) {
  // ---- 画面 ----
  const canvas = $("view"), renderer = new THREE.WebGLRenderer({ canvas, antialias: true });
  renderer.setPixelRatio(Math.min(2, devicePixelRatio));
  renderer.shadowMap.enabled = true;
  renderer.shadowMap.type = THREE.PCFShadowMap;
  const scene = new THREE.Scene(), camera = new THREE.PerspectiveCamera(36, 1, 0.02, 6);
  camera.up.set(0, 0, 1);
  const controls = new OrbitControls(camera, canvas);
  Object.assign(controls, { enableDamping: true, minDistance: 0.3, maxDistance: 2.2, maxPolarAngle: 1.5, enablePan: false });
  const sun = new THREE.DirectionalLight(0xfff4e4, 2.6);
  sun.position.set(-0.5, -0.45, 0.95);
  sun.castShadow = true;
  sun.shadow.mapSize.set(2048, 2048);
  Object.assign(sun.shadow.camera, { left: -0.5, right: 0.5, top: 0.5, bottom: -0.5, near: 0.2, far: 2.2 });
  sun.shadow.bias = -0.0004; sun.shadow.normalBias = 0.0006;
  sun.target.position.set(0, 0.05, 0);
  const fill = new THREE.HemisphereLight(0xdcebff, 0x5a6a78, 1.5);
  scene.add(sun, sun.target, fill);

  const geometry = name => {
    const { offset, vertices } = model.meshes[name];
    const buf = new THREE.InterleavedBuffer(new Float32Array(bin, offset, vertices * 6), 6), g = new THREE.BufferGeometry();
    g.setAttribute("position", new THREE.InterleavedBufferAttribute(buf, 3, 0));
    g.setAttribute("normal", new THREE.InterleavedBufferAttribute(buf, 3, 3));
    return g;
  };
  const material = (color, roughness = 0.5) => new THREE.MeshStandardMaterial({ color, roughness });
  const solid = (g, m) => { const o = new THREE.Mesh(g, m); o.castShadow = o.receiveShadow = true; o.matrixAutoUpdate = false; scene.add(o); return o; };

  const table = new THREE.Mesh(new THREE.CircleGeometry(3, 64), material(0x3d85b8, 0.95));
  table.receiveShadow = true;
  scene.add(table);
  const paint = () => {
    const room = new THREE.Color(getComputedStyle(document.body).backgroundColor);
    scene.background = room; scene.fog = new THREE.Fog(room, 1.6, 3.4);
    table.material.color.copy(room);
  };
  paint();
  matchMedia("(prefers-color-scheme:dark)").addEventListener("change", paint);
  new MutationObserver(paint).observe(document.documentElement, { attributes: true, attributeFilter: ["data-theme"] });

  // 盤は白・黒・淡いベージュを避けた、つや消しの2色。下に色画用紙を敷き、土台に同じ色の帯を巻く
  const paper = material(0x3f6fae, 0.95), sheetOf = new THREE.Mesh(new THREE.PlaneGeometry(0.54, 0.36), paper);
  sheetOf.position.z = 0.0003; sheetOf.receiveShadow = true;
  const c = document.createElement("canvas"), x2 = c.getContext("2d");
  c.width = c.height = 1024;
  for (let i = 0; i < 8; i++)
    for (let j = 0; j < 8; j++) { x2.fillStyle = (i + j) % 2 ? "#e39a2e" : "#1f6b52"; x2.fillRect(i * 128, (7 - j) * 128, 128, 128); }
  const map = new THREE.CanvasTexture(c);
  map.colorSpace = THREE.SRGBColorSpace; map.anisotropy = 8;
  const edge = material(0x1f6b52, 0.9), top = new THREE.Mesh(new THREE.BoxGeometry(8 * SQ, 8 * SQ, TOP), [edge, edge, edge, edge, new THREE.MeshStandardMaterial({ map, roughness: 0.9 }), edge]);
  top.position.z = TOP / 2; top.castShadow = top.receiveShadow = true;
  scene.add(sheetOf, top);
  const grey = material(0x8d9aa5, 0.8);
  for (const s of [-1, 1])
    for (const [w, d, h, x, y] of [[BOX.w + 2 * BOX.wall, BOX.d + 2 * BOX.wall, 0.002, 0, 0],
      ...[-1, 1].flatMap(k => [[BOX.wall, BOX.d + 2 * BOX.wall, BOX.h, k * (BOX.w + BOX.wall) / 2, 0], [BOX.w, BOX.wall, BOX.h, 0, k * (BOX.d + BOX.wall) / 2]])]) {
      const b = new THREE.Mesh(new THREE.BoxGeometry(w, d, h), grey);
      b.position.set(s * BOX.x + x, BOX.y + y, h / 2); b.castShadow = b.receiveShadow = true; scene.add(b);
    }

  const white = material(0xf3f5f6, 0.35), dark = material(0x3a4650, 0.4), orange = material(0xe2562f, 0.5);
  const moving = ["arm_base_link", "arm_J1", "arm_J2", "arm_J3", "arm_J4", "arm_J5", "arm_J6", "gripper", "left_finger", "right_finger"]
    .map((n, i) => [solid(geometry(n), i > 7 ? orange : i === 6 ? dark : white), sim.links[i]]);
  moving.push([solid(geometry("band"), paper), sim.links[0]], ...["left_pad", "right_pad"].map((n, i) => [solid(geometry(n), dark), sim.links[8 + i]]));
  const ivory = material(0xf4f3ee, 0.5), ebony = material(0x1b1b1d, 0.5), shapes = {};
  const pieceMesh = new Map();
  for (const p of sim.pieces) {
    const m = solid(shapes[p.type] ??= geometry(p.type), p.white ? ivory : ebony);
    m.userData.piece = p;
    pieceMesh.set(p, m);
    moving.push([m, p.body]);
  }

  // マスの印: 選んだ駒、行けるマス、直前の手、キーボードの位置
  const tile = new THREE.PlaneGeometry(SQ, SQ), dot = new THREE.CircleGeometry(0.0052, 24), ring = new THREE.RingGeometry(0.0135, 0.0162, 40);
  const flat = (color, opacity) => new THREE.MeshBasicMaterial({ color, transparent: true, opacity, depthWrite: false });
  const inks = { last: flat(0xffd54a, 0.38), pick: flat(0xe2562f, 0.75), go: flat(0xe2562f, 0.95), key: flat(0x2f9bff, 0.6) };
  inks.go.depthTest = false;                                    // 行き先は手前の駒に隠れても見せる
  const marks = new THREE.Group();
  // マスの名前。実機の盤には書いていないので、カメラには写さない
  const names = new THREE.Group();
  for (const [i, t] of [..."abcdefgh12345678"].entries()) {
    const n = document.createElement("canvas"), g = n.getContext("2d");
    n.width = n.height = 64; g.font = "700 48px sans-serif"; g.textAlign = "center"; g.textBaseline = "middle"; g.fillStyle = "#fff"; g.fillText(t, 32, 34);
    const m = new THREE.Mesh(new THREE.PlaneGeometry(i < 8 ? 0.014 : 0.01, i < 8 ? 0.014 : 0.01), new THREE.MeshBasicMaterial({ map: new THREE.CanvasTexture(n), transparent: true }));
    m.position.set(i < 8 ? (i - 3.5) * SQ : -3.84 * SQ, i < 8 ? -4.35 * SQ : (i - 11.18) * SQ, i < 8 ? 0.001 : TOP + 0.0005);   // 段の数字は箱に隠れるので、マスの隅に書く
    names.add(m);
  }
  scene.add(marks, names);
  function mark() {
    marks.clear();
    const add = (g, ink, s, z) => { const m = new THREE.Mesh(g, inks[ink]); const [x, y] = squareXY(s); m.position.set(x, y, TOP + z); marks.add(m); };
    const last = game.history({ verbose: true }).pop();
    if (last) { add(tile, "last", last.from, 0.0002); add(tile, "last", last.to, 0.0002); }
    if (picked) {
      add(tile, "pick", picked, 0.0003);
      for (const m of game.moves({ square: picked, verbose: true })) add(m.captured ? ring : dot, "go", m.to, 0.0004);
    }
    if (cursor) add(tile, "key", cursor, 0.00035);
  }

  const seats = { seat: [[0, -0.53, 0.8], [0, 0.03, 0.03]], side: [[-0.95, -0.12, 0.42], [0, 0.1, 0.12]], top: [[0, -0.12, 1.05], [0, 0.03, 0]] };
  let seat = "seat";
  const look = name => {
    seat = name;
    const [p, t] = seats[name], far = Math.max(1, 0.9 / camera.aspect);
    controls.target.set(...t);
    camera.position.set(...p).sub(controls.target).multiplyScalar(far).add(controls.target);
    controls.update();
    press("cam", name);
  };
  const press = (group, v) => $(group).querySelectorAll("button").forEach(b => b.setAttribute("aria-pressed", b.dataset.v === v));
  let sized = false;
  const sizer = new ResizeObserver(() => {
    const { clientWidth: w, clientHeight: h } = canvas.parentElement;
    renderer.setSize(w, h, false);
    camera.aspect = w / h; camera.updateProjectionMatrix();
    if (!sized) { sized = true; look(seat); }
  });
  sizer.observe(canvas.parentElement);

  // 計算結果の位置と向きを、3Dの部品に写す
  const pose = () => {
    const { xpos, xmat } = sim.d;
    for (const [o, b] of moving) {
      const p = b * 3, r = b * 9;
      o.matrix.set(xmat[r], xmat[r + 1], xmat[r + 2], xpos[p], xmat[r + 3], xmat[r + 4], xmat[r + 5], xpos[p + 1], xmat[r + 6], xmat[r + 7], xmat[r + 8], xpos[p + 2], 0, 0, 0, 1);
      o.matrixWorldNeedsUpdate = true;
    }
  };

  // ---- 斜めカメラ2台 ----
  const { width: W, height: H } = CAMERA, slices = {}, raw = new Uint8Array(W * H * 4), slip = d => (Math.random() * 2 - 1) * d;
  for (const type of Object.keys(model.pieces)) {
    const { offset, vertices } = model.meshes[type];
    slices[type] = slicesOf(new Float32Array(bin, offset, vertices * 6), 6);
  }
  const eyes = new Eyes(slices), target = new THREE.WebGLRenderTarget(W, H, { samples: 4, colorSpace: THREE.SRGBColorSpace });
  // 取り付けの狂い: 位置±10 mm、向き約±1度。画像処理には知らせず、マス目から求めさせる
  const lenses = CAMERA.spots.map((at, i) => {
    const c = new THREE.PerspectiveCamera(2 * Math.atan(H / 2 / CAMERA.focal) * 180 / Math.PI, W / H, 0.05, 4);
    c.up.set(slip(0.015), slip(0.015), 1);
    c.position.set(...at.map(v => v + slip(0.01)));
    c.lookAt(slip(0.01), slip(0.01), TOP + slip(0.01));
    return { c, sheet: $("photo" + i).getContext("2d") };
  });
  let seen = 0, off = 0, empty = null, regrips = 0;
  function photograph() {
    pose();
    marks.visible = names.visible = false;                      // 人のための印は写さない
    const images = lenses.map(({ c, sheet }) => {
      const image = new ImageData(W, H);
      renderer.setRenderTarget(target);
      renderer.render(scene, c);
      renderer.readRenderTargetPixels(target, 0, 0, W, H, raw);
      for (let v = 0; v < H; v++) image.data.set(raw.subarray((H - 1 - v) * W * 4, (H - v) * W * 4), v * W * 4);
      for (let i = 0; i < image.data.length; i++) if (i % 4 !== 3) image.data[i] += (Math.random() + Math.random() - 1) * 12;   // 撮像素子のノイズ
      sheet.putImageData(image, 0, 0);
      return image;
    });
    renderer.setRenderTarget(null);
    marks.visible = names.visible = true;
    return images;
  }
  const read = before => eyes.read(photograph(), before);
  function shoot(on) {
    const result = eyes.look(photograph(), on);
    if (!result) { $("seen").textContent = "盤のマス目が見えません。マスの中心にあるものとして動かします。"; return on.map(() => null); }
    on.forEach((p, i) => {
      const f = result.found[i], [tx, ty] = sim.position(p.piece);   // 答え合わせ。ロボットには渡さない
      if (f.ok) { seen++; off += Math.hypot(f.x - tx, f.y - ty) * 1e3; }
      result.views.forEach((v, k) => {
        const { sheet } = lenses[k], [u, w] = v.project(f.x, f.y, TOP);
        sheet.fillStyle = f.ok ? (p.white ? "#e6321e" : "#ffe23c") : "#ff00ff";
        for (const ring of result.shape(v, f).rings.filter((r, n) => n % 17 === 0)) for (const [a, b] of ring) sheet.fillRect(a - 1.5, b - 1.5, 3, 3);
        sheet.fillRect(u - 7, w - 1.5, 14, 3); sheet.fillRect(u - 1.5, w - 7, 3, 14);
      });
    });
    const lost = result.found.filter(f => !f.ok).length;
    $("seen").textContent = `${on.length - lost}個の駒を${Math.round(result.ms)}ミリ秒で見つけました。` + (lost ? `${lost}個は見つからず、マスの中心にあるものとします。` : "") + `本当の位置とのずれは平均${(off / Math.max(1, seen)).toFixed(2)} mm。`;
    shoot.last = result;
    return result.found.map(f => f.ok ? [f.x, f.y] : null);
  }
  shoot.before = () => { empty = photograph(); };
  shoot.held = (tip, piece) => {
    const r = shoot.side = eyes.held(empty, photograph(), tip, piece.white);
    r.boxes.forEach(([a, b, c, d], k) => {
      const { sheet } = lenses[k];
      sheet.lineWidth = 4; sheet.strokeStyle = r.held ? "#5dff8f" : "#ff3b5c";
      sheet.strokeRect(a - 5, b - 3, c - a + 10, d - b + 6);
    });
    $("grip").textContent = r.held ? "指の下に駒が見えます。つかめています。" : "指の下に駒が見えません。つかみ直します。";
    return r.held;
  };
  sim.onEvent = name => {
    if (name === "missed") { regrips++; $("again").textContent = `つかみ直し${regrips}回`; $("fault").setAttribute("aria-pressed", false); }
    if (name === "help") note = "3回つかめないか、駒が見つからなかったので、人に置いてもらいました。";
    if (name === "moved") note = "動いてしまった駒を、人に直してもらいました。";
  };
  $("fault").onclick = () => { sim.fault = !sim.fault; $("fault").setAttribute("aria-pressed", sim.fault); };

  // ---- 対局 ----
  let game = new Chess(), picked = null, cursor = null, thinking = false, ticket = 0, placed = 0, sum = 0, note = "";
  const myTurn = () => game.turn() === "w" && !sim.busy && !thinking && !game.isGameOver();
  const NAMES = { p: "ポーン", n: "ナイト", b: "ビショップ", r: "ルーク", q: "クイーン", k: "キング" };

  function restore(pgn) {
    ticket++; thinking = false; picked = null;
    game = new Chess();
    if (pgn) try { game.loadPgn(pgn); } catch { game = new Chess(); }
    sim.reset(game.board());
    refresh();
    if (game.turn() === "b" && !game.isGameOver()) reply();
  }
  function play(move) {
    picked = null; note = "";
    const before = new Chess();
    before.loadPgn(game.pgn());
    const m = game.move(move), robot = m.color === "b";
    playMove(sim, m, robot, r => {
      if (r.error !== undefined) { placed++; sum += r.error; }
      if (!r.ok && !r.piece.square) { note = "取った駒が箱に入らなかったので、入れ直しました。"; sim.put(r.piece, r.piece.slot); }
      refresh();
    });
    sim.then(() => {
      if (!robot) {                                             // ロボットには手を知らせず、画像から読み取らせる
        const r = read(before);
        $("read").textContent = r.san === m.san ? `あなたの手を${m.san}と読み取りました(${r.options}通りの候補から、${Math.round(r.ms)}ミリ秒)。`
          : `あなたの手${m.san}を読み取れませんでした(${r.san ? r.san + "と判断" : r.why})。正しい手を教えて続けます。`;
      }
      if (!robot && !game.isGameOver()) reply();
      refresh();
    });
    store.set("pgn", game.pgn());
    refresh();
  }
  let worker = null;
  async function ask(pgn, level) {
    try {
      worker ??= new Worker(new URL("./ai.js", import.meta.url), { type: "module" });
      return await new Promise((ok, fail) => { worker.onmessage = e => ok(e.data); worker.onerror = fail; worker.postMessage({ pgn, level }); });
    } catch {                                                   // Workerを使えない環境では、この場で考える
      worker = null;
      return (await import("./ai.js")).think(pgn, level);
    }
  }
  function reply() {
    thinking = true;
    const id = ++ticket;
    worker?.terminate(); worker = null;                         // 取り消した手をまだ考えていたら止める
    ask(game.pgn(), $("level").value).then(san => { if (id === ticket) { thinking = false; play(san); } });
  }
  function refresh() {
    let head, body = "";
    if (game.isGameOver() && !sim.busy) {
      head = game.isCheckmate() ? (game.turn() === "b" ? "チェックメイト。あなたの勝ち" : "チェックメイト。ロボットの勝ち") : "引き分け";
      body = "「新しい対局」でもう一度指せます。";
    } else if (game.turn() === "w" && !sim.busy) {
      head = game.isCheck() ? "チェックされています" : "あなたの番です";
      body = picked ? `${NAMES[game.get(picked).type]}の行き先を選んでください。` : "白い駒を選んでください。";
    } else if (thinking) head = "ロボットが考えています";
    else { head = sim.queue.length ? "ロボットの番です" : "あなたの駒を動かしています"; body = sim.label; }
    $("turn").textContent = head;
    $("doing").textContent = [note, body].filter(Boolean).join(" ");
    $("count").textContent = `${placed}個`;
    $("error").textContent = placed ? `${(sum / placed).toFixed(1)} mm` : "-";
    $("undo").disabled = !game.history().length;
    const h = game.history(), rows = [];
    for (let i = 0; i < h.length; i += 2) {
      const li = document.createElement("li");
      for (const t of [`${i / 2 + 1}.`, h[i], h[i + 1] ?? ""]) li.append(Object.assign(document.createElement("span"), { textContent: t }));
      rows.push(li);
    }
    if ($("moves").childElementCount !== rows.length || $("moves").lastChild?.textContent !== rows.at(-1)?.textContent) {
      $("moves").replaceChildren(...rows);
      $("moves").scrollTop = 1e6;
    }
    mark();
  }

  function choose(s) {
    if (!myTurn() || !s) return;
    const own = game.get(s)?.color === "w";
    const move = picked && game.moves({ square: picked, verbose: true }).find(m => m.to === s);
    if (move) return play({ from: picked, to: s, promotion: "q" });
    picked = own && s !== picked ? s : null;
    refresh();
  }
  const ray = new THREE.Raycaster();
  let down = null;
  canvas.addEventListener("pointerdown", e => { down = [e.clientX, e.clientY]; });
  canvas.addEventListener("pointerup", e => {
    if (!down || Math.hypot(e.clientX - down[0], e.clientY - down[1]) > 8) return;
    const r = canvas.getBoundingClientRect();
    ray.setFromCamera(new THREE.Vector2((e.clientX - r.left) / r.width * 2 - 1, 1 - (e.clientY - r.top) / r.height * 2), camera);
    const flatHit = ray.intersectObject(top)[0]?.point;
    const under = flatHit && Math.abs(flatHit.x) < 4 * SQ && Math.abs(flatHit.y) < 4 * SQ
      ? "abcdefgh"[Math.floor(flatHit.x / SQ + 4)] + (Math.floor(flatHit.y / SQ + 4) + 1) : null;
    const hits = ray.intersectObjects([...pieceMesh.values()]).map(h => h.object.userData.piece.square), piece = hits[0];
    cursor = null;
    // 行き先を選ぶときは、手前の駒に隠れていても、指したマスを優先する
    const legal = picked ? game.moves({ square: picked, verbose: true }).map(m => m.to) : [];
    const movable = q => q && game.get(q)?.color === "w" && game.moves({ square: q }).length;
    choose(legal.includes(piece) ? piece : legal.includes(under) ? under : [...hits, under].find(movable) ?? piece ?? under);
  });
  canvas.addEventListener("keydown", e => {
    const d = { ArrowLeft: [-1, 0], ArrowRight: [1, 0], ArrowUp: [0, 1], ArrowDown: [0, -1] }[e.key];
    if (d) {
      const f = cursor ? "abcdefgh".indexOf(cursor[0]) + d[0] : 4, r = cursor ? +cursor[1] + d[1] : 2;
      cursor = "abcdefgh"[Math.max(0, Math.min(7, f))] + Math.max(1, Math.min(8, r));
      mark();
    } else if (e.key === "Enter" || e.key === " ") choose(cursor);
    else return;
    e.preventDefault();
  });

  $("new").onclick = () => { placed = sum = 0; note = ""; store.set("pgn", ""); restore(""); };
  $("undo").onclick = () => {
    game.undo();
    if (game.turn() === "b") game.undo();
    note = "";
    store.set("pgn", game.pgn());
    restore(game.pgn());
  };
  let speed = +(store.get("speed") ?? 2);
  $("speed").onclick = e => { if (e.target.dataset.v) { speed = +e.target.dataset.v; store.set("speed", speed); press("speed", String(speed)); } };
  press("speed", String(speed));
  $("cam").onclick = e => e.target.dataset.v && look(e.target.dataset.v);
  $("level").value = store.get("level") ?? "easy";
  $("level").onchange = () => store.set("level", $("level").value);

  // ---- 毎フレーム ----
  let before = performance.now(), owed = 0, shown = "", idle = 0;
  const frame = now => {
    owed = Math.min(0.25, owed + Math.min(0.05, (now - before) / 1e3) * speed);
    before = now;
    idle = sim.busy ? 0 : idle + 1;
    const limit = performance.now() + 12;                       // 計算が追いつかない端末では、ゆっくり動かす
    try {
      while (owed >= 0.002 && performance.now() < limit) { if (idle < 60) sim.step(); owed -= 0.002; }
    } catch (e) {
      console.error(e);
      sim.reset(game.board());
      note = "ロボットが動けなくなったので、局面どおりに並べ直しました。";
      if (game.turn() === "b" && !game.isGameOver()) reply();
      refresh();
    }
    const state = sim.label + sim.busy;
    if (state !== shown) { shown = state; refresh(); }
    pose();
    controls.update();
    renderer.render(scene, camera);
    requestAnimationFrame(frame);
  };
  restore(store.get("pgn"));
  requestAnimationFrame(frame);
  shoot.read = read;
  shoot.view = () => eyes.open(photograph());
  shoot.photograph = photograph; shoot.lenses = lenses;
  return shoot;
}
