"""Băng tải nhận hàng + cảm biến quang ở máng.

MuJoCo không có băng tải sẵn nên "kéo" kiện bằng cách đặt vận tốc cho kiện đang nằm trên mặt băng.
Cảm biến quang báo máng của dãy nào đã có kiện thì băng dãy đó dừng: mỗi máng chỉ 1 kiện chờ ở cửa.
"""
import mujoco
import numpy as np

PITCH = 0.75        # m: khoảng cách tâm tối thiểu giữa 2 kiện liền nhau trên băng (kiện dài tối đa 0.4 m + khe)
INFEED_ZONE = 0.8   # m: vùng đầu băng phải trống mới đặt kiện mới lên


def spawn_parcels(spec, gm, rng, per_lane=(1, 3)):
    """Đặt kiện trên mặt băng các dãy nhận hàng. per_lane: (min, max) kiện mỗi dãy, hoặc dict id dãy -> số kiện."""
    cv, c, fz = gm["conveyor"], gm["cell"], gm["floor_z"]
    yT = gm["ny"] * c / 2 + cv["chute"]["top_out"]
    zT = fz + cv["height"]
    parcels = []
    for p in gm["pickups"]:
        n = per_lane[p["id"]] if isinstance(per_lane, dict) else int(rng.integers(per_lane[0], per_lane[1]))
        for q in range(n):
            hx, hy, hz = rng.uniform(0.12, 0.2), rng.uniform(0.09, 0.15), rng.uniform(0.06, 0.12)
            name = f"parcel_{p['id']}_{q}"
            b = spec.worldbody.add_body(name=name, pos=[p["xy"][0], yT + 0.4 + q * 0.7 + rng.uniform(0, 0.2), zT + hz + 0.005])
            b.add_freejoint()
            shade = rng.uniform(0.85, 1.1)
            b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=float(rng.uniform(0.8, 3.0)),
                       rgba=[0.72 * shade, 0.55 * shade, 0.36 * shade, 1])
            parcels.append((name, p["id"]))
    return parcels


def pool_xy(gm, k):
    """Chỗ để kiện dự trữ trên nền nhà, ngoài kho phía Đông."""
    c = gm["cell"]
    return (gm["nx"] * c / 2 + 4 + (k % 10) * 0.6, -gm["ny"] * c / 2 + (k // 10) * 0.6)


def spawn_pool(spec, gm, n, seed=3):
    """n kiện dự trữ đặt trên nền nhà; Feeder đưa dần lên băng và thu hồi từ bao về."""
    rng = np.random.default_rng(seed)
    out = []
    for k in range(n):
        hx, hy, hz = rng.uniform(0.12, 0.2), rng.uniform(0.09, 0.15), rng.uniform(0.06, 0.12)
        x, y = pool_xy(gm, k)
        b = spec.worldbody.add_body(name=f"parcel_P{k:03d}", pos=[x, y, hz + 0.01])
        b.add_freejoint()
        shade = rng.uniform(0.85, 1.1)
        b.add_geom(type=mujoco.mjtGeom.mjGEOM_BOX, size=[hx, hy, hz], mass=float(rng.uniform(0.8, 3.0)),
                   rgba=[0.72 * shade, 0.55 * shade, 0.36 * shade, 1])
        out.append((f"parcel_P{k:03d}", None))
    return out


class Conveyors:
    def __init__(self, m, gm, parcels):
        cv, c, fz = gm["conveyor"], gm["cell"], gm["floor_z"]
        E = gm["ny"] * c / 2
        self.speed, self.half_w = cv["speed"], cv["width"] / 2
        self.yT, self.zT = E + cv["chute"]["top_out"], fz + cv["height"]
        self.yB, self.zB = E - cv["chute"]["overhang"], fz + cv["chute"]["bottom"]
        self.lane_x = {p["id"]: p["xy"][0] for p in gm["pickups"]}
        self.lane_of = dict(parcels)                    # tên kiện -> id dãy đang chở nó (None = không trên băng)
        self.parcels = parcels
        self.dof = {n: m.jnt_dofadr[m.body(n).jntadr[0]] for n, _ in parcels}

    def chute_has_parcel(self, d):
        """Tập id dãy có kiện nằm trên máng (giữa đỉnh máng và cửa)."""
        busy = set()
        for name, lane in self.lane_of.items():
            if lane is None:
                continue
            p = d.body(name).xpos
            if self.yB - 0.2 < p[1] < self.yT - 0.02 and p[2] > self.zB:
                busy.add(lane)
        return busy

    def on_belt(self, d):
        """id dãy -> [(y, tên kiện)] các kiện đang nằm trên mặt băng, xếp từ đầu gần máng ra."""
        out = {}
        for name, lane in self.lane_of.items():
            if lane is None:
                continue
            p = d.body(name).xpos
            if p[1] > self.yT and abs(p[0] - self.lane_x[lane]) < self.half_w and p[2] < self.zT + 0.3:
                out.setdefault(lane, []).append((p[1], name))
        for v in out.values():
            v.sort()
        return out

    def infeed_clear(self, d, lane, belt_end):
        """Cảm biến đầu băng: khoảng INFEED_ZONE cuối băng (chỗ đặt kiện mới) không có kiện."""
        return all(y < belt_end - INFEED_ZONE for y, _ in self.on_belt(d).get(lane, []))

    def drive(self, d, stopped):
        """Băng tích luỹ theo vùng (zero-pressure accumulation): kiện chỉ chạy khi kiện phía trước cách đủ PITCH;
        kiện đầu tiên chỉ chạy khi dãy không bị dừng (máng trống, cửa đóng). Kiện đứng thì giữ yên, không xô nhau."""
        for lane, items in self.on_belt(d).items():
            ahead_y, ahead_moving = None, lane not in stopped
            for y, name in items:
                moving = ahead_moving if ahead_y is None else (ahead_moving or y - ahead_y > PITCH)
                a = self.dof[name]
                d.qvel[a:a + 2] = [0.0, -self.speed if moving else 0.0]
                ahead_y, ahead_moving = y, moving
