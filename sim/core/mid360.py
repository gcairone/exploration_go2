"""Livox Mid-360 + built-in IMU (ICM-40609 class) for MuJoCo.

Lidar: MuJoCo ray casting (mj_multiRay) with the real Mid-360 non-repetitive scan pattern
(livox_laser_simulation/scan_mode/mid360.csv, MIT), 200 kpts/s, 10 Hz scans. Rays are cast in 5 ms
packets (1000 pts) from the sensor pose *at that instant*, so motion distortion is physical: points are
reported in the sensor frame at their own time with a per-point time offset, as a Livox driver does
(FAST-LIO deskews them with the IMU).
Post-processing (all configurable in `LidarCfg`): range-dependent noise, angular jitter, min/max range,
incidence-angle dropout, random dropout, intensity from incidence angle.
IMU: gyro/accel from MuJoCo sensors at the sensor site + white noise + bias random walk.
"""
from dataclasses import dataclass, field
import pathlib
import numpy as np
import mujoco

_PATTERN_SRC = pathlib.Path(__file__).parents[1] / "third_party/livox_laser_simulation/scan_mode/mid360.csv"
_PATTERN_NPZ = pathlib.Path(__file__).parents[1] / ".cache/mid360_pattern.npz"
G = 9.81


@dataclass
class LidarCfg:
    pos: tuple = (0.0, 0.0, 0.10)       # sensor optical centre in the base frame (m)
    rpy: tuple = (0.0, 0.0, 0.0)        # sensor orientation in the base frame (rad)
    rate_hz: float = 10.0
    pts_per_s: int = 200_000
    packet_hz: float = 200.0            # lidar/IMU sampling tick (1000 pts per packet)
    min_range: float = 0.1
    max_range: float = 40.0
    range_sigma: float = 0.02           # m, 1 sigma (spec: <= 2 cm @ 10 m)
    range_sigma_per_m: float = 0.0005   # extra sigma per metre of range
    angle_sigma_deg: float = 0.05       # per-axis angular jitter (spec: < 0.15 deg)
    dropout: float = 0.005              # random per-point dropout probability
    grazing_start_deg: float = 78.0     # incidence beyond this starts dropping points ...
    grazing_end_deg: float = 89.0       # ... certain loss here
    reflectivity: float = 0.6
    geomgroup: tuple = (1, 1, 0, 0, 0, 0)   # world groups 0,1; the robot (groups 2,3) is invisible
    seed: int = 0


@dataclass
class ImuCfg:
    gyro_sigma: float = 7e-4            # rad/s per sample (~0.0038 dps/sqrt(Hz) at 100 Hz BW)
    accel_sigma: float = 6e-3           # m/s^2 per sample (~65 ug/sqrt(Hz))
    gyro_bias0_sigma: float = 2e-3      # rad/s initial bias
    accel_bias0_sigma: float = 2e-2     # m/s^2
    gyro_bias_rw: float = 2e-5          # rad/s/sqrt(s)
    accel_bias_rw: float = 2e-4         # m/s^2/sqrt(s)
    seed: int = 1


def load_pattern():
    if _PATTERN_NPZ.exists():
        z = np.load(_PATTERN_NPZ); return z["az"], z["el"]
    a = np.loadtxt(_PATTERN_SRC, delimiter=",", skiprows=1)
    az, el = np.radians(a[:, 1]), np.pi / 2 - np.radians(a[:, 2])   # elevation = 90 deg - zenith
    _PATTERN_NPZ.parent.mkdir(exist_ok=True)
    np.savez_compressed(_PATTERN_NPZ, az=az.astype(np.float32), el=el.astype(np.float32))
    return az, el


def rot_rpy(r, p, y):
    cr, sr, cp, sp, cy, sy = np.cos(r), np.sin(r), np.cos(p), np.sin(p), np.cos(y), np.sin(y)
    return np.array([[cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
                     [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
                     [-sp, cp * sr, cp * cr]])


def add_imu_site(site_name="mid360", cfg=LidarCfg()):
    """spec_edit: a site on the base at the sensor pose + accelerometer and gyro on it."""
    R = rot_rpy(*cfg.rpy)
    q = np.zeros(4); mujoco.mju_mat2Quat(q, R.ravel())
    def edit(spec):
        base = spec.body("base")
        base.add_site(name=site_name, pos=list(cfg.pos), quat=q.tolist(), size=[0.01, 0.01, 0.01])
        spec.add_sensor(name="imu_acc", type=mujoco.mjtSensor.mjSENS_ACCELEROMETER,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site_name)
        spec.add_sensor(name="imu_gyro", type=mujoco.mjtSensor.mjSENS_GYRO,
                        objtype=mujoco.mjtObj.mjOBJ_SITE, objname=site_name)
    return edit


class Mid360:
    def __init__(self, model, cfg=LidarCfg(), imu=ImuCfg(), site_name="mid360"):
        self.m, self.cfg, self.icfg = model, cfg, imu
        self.az, self.el = load_pattern()
        self.dirs = np.stack([np.cos(self.el) * np.cos(self.az), np.cos(self.el) * np.sin(self.az),
                              np.sin(self.el)], 1).astype(np.float64)
        self.npat = len(self.az)
        self.per_packet = int(round(cfg.pts_per_s / cfg.packet_hz))
        self.site = mujoco.mj_name2id(model, mujoco.mjtObj.mjOBJ_SITE, site_name)
        self.rng = np.random.default_rng(cfg.seed); self.irng = np.random.default_rng(imu.seed)
        self.gmask = np.array(cfg.geomgroup, np.uint8)
        self.k = 0
        self.gb = self.irng.normal(0, imu.gyro_bias0_sigma, 3); self.ab = self.irng.normal(0, imu.accel_bias0_sigma, 3)
        self.sa = model.sensor("imu_acc").adr[0]; self.sg = model.sensor("imu_gyro").adr[0]

    def packet(self, data):
        """Cast the next packet from the current sensor pose. Returns (xyz in sensor frame, intensity,
        time offset within packet is 0 -> caller adds it)."""
        c = self.cfg; n = self.per_packet
        idx = (self.k + np.arange(n)) % self.npat; self.k += n
        d = self.dirs[idx]
        if c.angle_sigma_deg > 0:   # angular jitter
            d = d + self.rng.normal(0, np.radians(c.angle_sigma_deg), d.shape) * 1.0
            d /= np.linalg.norm(d, axis=1, keepdims=True)
        R = data.site_xmat[self.site].reshape(3, 3)       # sensor -> world
        origin = data.site_xpos[self.site].copy()
        vec = (d @ R.T).ravel()
        geomid = np.zeros(n, np.int32); dist = np.zeros(n); normal = np.zeros(3 * n)
        mujoco.mj_multiRay(self.m, data, origin, vec, self.gmask, True, -1, geomid, dist, normal, n, c.max_range)
        hit = (geomid >= 0) & (dist >= c.min_range) & (dist <= c.max_range)
        nrm = normal.reshape(n, 3)
        cosi = np.clip(np.abs(np.sum(nrm * (vec.reshape(n, 3)), 1)), 0, 1)   # |cos(incidence)|
        inc = np.degrees(np.arccos(cosi))
        p_loss = np.clip((inc - c.grazing_start_deg) / (c.grazing_end_deg - c.grazing_start_deg), 0, 1)
        keep = hit & (self.rng.random(n) > np.maximum(p_loss, c.dropout))
        r = dist[keep] + self.rng.normal(0, 1, keep.sum()) * (c.range_sigma + c.range_sigma_per_m * dist[keep])
        xyz = d[keep] * r[:, None]                        # sensor frame (jittered direction, noisy range)
        inten = np.clip(255 * c.reflectivity * cosi[keep] + self.rng.normal(0, 4, keep.sum()), 1, 255)
        return xyz.astype(np.float32), inten.astype(np.float32)

    def imu(self, data, dt):
        i = self.icfg
        self.gb += self.irng.normal(0, i.gyro_bias_rw * np.sqrt(dt), 3)
        self.ab += self.irng.normal(0, i.accel_bias_rw * np.sqrt(dt), 3)
        acc = data.sensordata[self.sa:self.sa + 3] + self.ab + self.irng.normal(0, i.accel_sigma, 3)
        gyr = data.sensordata[self.sg:self.sg + 3] + self.gb + self.irng.normal(0, i.gyro_sigma, 3)
        return acc.copy(), gyr.copy()   # acc in m/s^2 (specific force), gyr in rad/s, sensor frame


class SensorRig:
    """Runs a Go2Sim and the Mid-360 in lock-step. advance() returns (imu_samples, scans):
    imu_samples: list of (t, acc[3], gyr[3]); scans: list of dicts(t0, points[N,3], intensity[N], dt[N])."""
    def __init__(self, sim, lidar_cfg=LidarCfg(), imu_cfg=ImuCfg()):
        self.sim, self.lidar = sim, Mid360(sim.model, lidar_cfg, imu_cfg)
        self.packets_per_scan = int(round(lidar_cfg.packet_hz / lidar_cfg.rate_hz))
        self.tick = 1.0 / lidar_cfg.packet_hz; self.next_tick = sim.data.time + self.tick
        self._buf = []; self._poses = []; self._t0 = None

    def step(self):
        """One physics step. Returns (imu, scan): imu = (t, acc, gyr) when an IMU/lidar tick fell on this
        step, else None; scan = dict when a 10 Hz scan was completed, else None."""
        sim = self.sim
        sim.advance(sim.dt)
        if sim.data.time < self.next_tick - 1e-9:
            return None, None
        t = sim.data.time; self.next_tick += self.tick
        acc, gyr = self.lidar.imu(sim.data, self.tick)
        if self._t0 is None: self._t0 = t - self.tick
        xyz, inten = self.lidar.packet(sim.data)
        T = np.eye(4); T[:3, :3] = sim.data.site_xmat[self.lidar.site].reshape(3, 3); T[:3, 3] = sim.data.site_xpos[self.lidar.site]
        self._buf.append((t - self._t0, xyz, inten)); self._poses.append(T)
        scan = None
        if len(self._buf) == self.packets_per_scan:
            toff = np.concatenate([np.full(len(x), tt) for tt, x, _ in self._buf])
            scan = dict(t0=self._t0, points=np.concatenate([x for _, x, _ in self._buf]),
                        intensity=np.concatenate([i for _, _, i in self._buf]), dt=toff.astype(np.float32),
                        pkt=np.concatenate([np.full(len(x), j, np.int16) for j, (_, x, _) in enumerate(self._buf)]),
                        gt_poses=np.array(self._poses))   # sensor->world per packet (evaluation only)
            self._buf = []; self._poses = []; self._t0 = None
        return (t, acc, gyr), scan

    def advance(self, seconds):
        sim = self.sim; end = sim.data.time + seconds; imus, scans = [], []
        while sim.data.time < end - 1e-9:
            imu, scan = self.step()
            if imu is not None: imus.append(imu)
            if scan is not None: scans.append(scan)
        return imus, scans
