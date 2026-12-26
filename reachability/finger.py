"""長い指の3Dモデルを assets/long_finger/ に作る。座標は公式の指と同じ(原点はフランジ面、zは指先向き、内側の面がy=0)。"""
import numpy as np
import trimesh

from cobotta import LONG_FINGER, ROOT  # noqa: F401

ROOT_Z, TIP_Z = 35.2, 77.0             # グリッパ本体の端面から指先まで 41.8 mm
WIDTH, ROOT_T, TIP_T = 8.0, 8.0, 5.0   # 幅、根元と先端の厚さ[mm]


def finger(side):
    pts = [(x, side * y, z) for x in (-WIDTH / 2, WIDTH / 2)
           for y, z in ((0, ROOT_Z), (ROOT_T, ROOT_Z), (0, TIP_Z), (TIP_T, TIP_Z))]
    return trimesh.convex.convex_hull(np.array(pts))


def main():
    LONG_FINGER.mkdir(parents=True, exist_ok=True)
    for name, side in (("left_finger", 1), ("right_finger", -1)):
        mesh = finger(side)
        assert mesh.is_watertight
        mesh.export(LONG_FINGER / f"{name}.stl")
    length = TIP_Z - ROOT_Z
    for label, force in (("6 N(公式の最小把持力)", 6), ("20 N(公式の最大把持力)", 20)):
        # 根元固定の片持ちはり。先細りを無視して薄い先端の厚さで計算する(安全側)
        inertia = WIDTH * TIP_T**3 / 12
        print(f"{label}: たわみ {force * length**3 / (3 * 3000 * inertia):.2f} mm、"
              f"曲げ応力 {force * length * TIP_T / 2 / inertia:.0f} MPa(PLA、ヤング率3 GPaと仮定)")


if __name__ == "__main__":
    main()
