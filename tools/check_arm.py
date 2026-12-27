"""dump_routes.mjs の姿勢で、腕が自分、盤、箱、駒の層にぶつからないかを公式の形状で調べる。

使い方: .venv/bin/python tools/check_arm.py 関節角のファイル 番号(0〜3)   4つに分けて並べて実行できる
指は調べない(sim.jsの chooseOpen と物理計算が受け持つ)。
"""
import json
import sys
from pathlib import Path

import coal

sys.path.insert(0, str(Path(__file__).resolve().parent.parent / "reachability"))
from cobotta import ARM_LINKS, CONNECTED, Cobotta, box, distance  # noqa: E402

part=int(sys.argv[2]);r=Cobotta("long");rows=json.load(open(sys.argv[1]))[part::4]
arm=ARM_LINKS+["gripper_base"]
pairs=[(a,b) for i,a in enumerate(arm) for b in arm[i+1:] if frozenset((a,b)) not in CONNECTED]
# ロボット座標。盤、箱2つ、キングの高さの駒の層(グリッパより上の腕だけ)、机
fixed={"盤":box((.272,.272,.002),(.216,0,.001)),"箱左":box((.096,.076,.04),(.148,-.181,.02)),"箱右":box((.096,.076,.04),(.148,.181,.02)),"駒の層":box((.272,.272,.062),(.216,0,.033))}
low={}
def upd(k,d,n):
    if d<low.get(k,(9,))[0]: low[k]=(d,n)
for name,*q in rows:
    P=r.placed(r.fk(q))
    for a,b in pairs:
        if coal.collide(*P[a],*P[b],coal.CollisionRequest(),coal.CollisionResult()): upd(("自己",a,b),0,name)
    for a in arm[2:]:
        for k,o in fixed.items(): upd((k,"腕"),distance(P[a],o),name+" "+a)
for k,v in low.items(): print(k,round(v[0]*1e3,1),"mm",v[1])
print(len(rows))
sys.exit(any(v[0] == 0 for v in low.values()))
