// 体験ページと同じ軌道を作り、途中の関節角をファイルに書き出す。check_arm.py が使う。使い方: node tools/dump_routes.mjs 出力先
// マスからマスは3通りに1つ、箱へはすべて
import {readFileSync,writeFileSync} from "node:fs"; import load from "../docs/vendor/mujoco.js"; import {Sim,squareXY,TOP} from "../docs/sim.js";
const model=JSON.parse(readFileSync(new URL("../docs/models/models.json", import.meta.url)));const sim=new Sim(await load(),model,{});const home=sim.at,out=[];sim.pieces=[];
const S=[..."abcdefgh"].flatMap(f=>[..."12345678"].map(r=>f+r));let k=0;
for(const a of S)for(const b of [...S,"0","1"]){if(a===b)continue;if(k++%3&&b.length>1)continue;sim.at=home;
const to=b.length>1?[...squareXY(b),TOP]:sim.traySlot(+b);const r=sim.chooseRoute({type:["queen","rook","pawn"][k%7%3]},squareXY(a),to);
for(const n of ["above","down","carry","place"])for(const p of r[n].paths)for(const t of [.25,.5,.75,1])out.push([a+">"+b+":"+n,...p.at(p.time*t).map(v=>+v.toFixed(5))]);}
writeFileSync(process.argv[2],JSON.stringify(out));console.log(out.length);
