"""独立于训练动作的质量核验。使用原始时间，禁止用网格间隔推断设备频率。"""
import json
import numpy as np


def distribution(values):
    values = np.asarray(values)
    values = values[np.isfinite(values)]
    if not len(values):
        return None
    return dict(mean=float(values.mean()), p50=float(np.median(values)),
                p95=float(np.percentile(values, 95)), p99=float(np.percentile(values, 99)),
                maximum=float(values.max()))


def camera_quality(raw, name, aligned, dest):
    source = raw.get("cameras/"+name)
    if source is None:
        return
    t = source["timestamp_ns"][:]
    delta = np.diff(t)
    diag = dict(received=len(t), bad_time=int((~source["time_valid"][:]).sum()),
                interval_ms=distribution(delta[delta > 0]/1e6),
                fps=(len(t)-1)*1e9/float(t[-1]-t[0]) if t[-1] > t[0] else None,
                matched=int(aligned["valid"][:].sum()), grid=len(aligned["valid"]),
                ratio=float(len(source["bytes"])/(np.prod(source.attrs["shape"])*len(t))))
    metadata = raw.get("metadata/"+name)
    frames = np.full(len(t), -1, np.int64)
    if metadata is not None:
        # 仅同一个 ROS Header 认作同帧，不能用邻帧的曝光数据补齐。
        lut = {ns: i for i, ns in enumerate(metadata["timestamp_ns"][:])}
        indices = np.array([lut.get(ns, -1) for ns in t], dtype=np.int64)
        dest["metadata_index"] = indices
        rows = [json.loads(s) for s in metadata["json_data"].asstr()[:]]
        for field in ("frame_number", "frame_timestamp", "actual_exposure", "gain_level"):
            if field == "frame_number":
                data = frames
            else:
                data = np.full(len(t), np.nan)
            for j in np.flatnonzero(indices >= 0):
                row = rows[indices[j]]
                if field in row:
                    data[j] = row[field]
            dest[field] = data
    numbers = frames[frames >= 0]
    diag.update(metadata_frames=len(numbers),
                frame_number_gaps=int(np.maximum(np.diff(numbers)-1, 0).sum()) if len(numbers) > 1 else None)
    dest["summary"] = json.dumps(diag)


def fk_quality(raw, fk, dest, tolerance_ms=5):
    """直接位姿为基准，报告相邻关节反馈时间差和旋转最短角。"""
    if "follower/pose" not in raw or "follower/joint" not in raw:
        return
    pose, joint = raw["follower/pose"], raw["follower/joint"]
    p = np.flatnonzero(pose["valid"][:])
    j = np.flatnonzero(fk["valid"][:])
    if not len(j):
        return
    ts, t = joint["timestamp_ns"][:][j], pose["timestamp_ns"][:][p]
    k = np.searchsorted(ts, t)
    lo, hi = np.maximum(0, k-1), np.minimum(k, len(ts)-1)
    pick = np.where(abs(ts[lo]-t) <= abs(ts[hi]-t), lo, hi)
    offset = ts[pick]-t
    ok = abs(offset) <= tolerance_ms*1e6
    a, b = pose["eef_quat"][:][p[ok]], fk["eef_quat"][:][j[pick[ok]]]
    dest["joint_raw_index"], dest["pose_raw_index"] = j[pick[ok]], p[ok]
    dest["offset_ns"] = offset[ok]
    xyz = abs(a[:, :3]-b[:, :3])*1000
    angle = np.degrees(2*np.arccos(np.clip(abs((a[:, 3:]*b[:, 3:]).sum(1)), 0, 1)))
    distance = np.linalg.norm(xyz, axis=1)
    q = joint["qpos"][:][j]
    speed = np.r_[np.nan, np.max(abs(np.diff(q, axis=0)), axis=1)*1e9/np.diff(ts)][pick[ok]]
    dest["speed_rad_s"], dest["xyz_mm"] = speed, xyz
    dest["distance_mm"], dest["angle_deg"] = distance, angle
    summary = dict(valid_pose=len(p), pairs=len(a), tolerance_ms=tolerance_ms)
    for key, mask in (("all", np.ones(len(speed), bool)), ("slow", speed < .02),
                      ("medium", (speed >= .02) & (speed < .5)), ("fast", speed >= .5)):
        summary[key] = dict(count=int(mask.sum()), distance_mm=distribution(distance[mask]),
                            angle_deg=distribution(angle[mask]),
                            xyz_mm=[distribution(axis[mask]) for axis in xyz.T])
    dest["summary"] = json.dumps(summary)


def settling(raw, dest, cfg, end):
    """独立核验六轴停发末段。夹爪单独看稳定范围，不改变动作来源。"""
    keys = ("leader/joint", "follower/joint", "follower/gripper", "follower/status")
    if any(k not in raw for k in keys):
        return
    leader, joint, grip, status = [raw[k] for k in keys]
    def stream(group, field):
        use = group["valid"][:]
        return group["timestamp_ns"][:][use], group[field][:][use]
    t, target = stream(leader, "qpos")
    jt, q = stream(joint, "qpos")
    gt, width = stream(grip, "width")
    st, errors = stream(status, "err_code")
    faults = (errors != 0) | (stream(status, "arm_status")[1] != 0)
    rows = []
    for i, (start, stop) in enumerate(zip(t, np.r_[t[1:], end])):
        if stop-start < cfg.settle_min_ms*1e6:
            continue
        window = stop-round(cfg.settle_window_ms*1e6)
        good = True
        for stamps, tol in ((jt, cfg.sync_tolerance_ms), (gt, cfg.sync_tolerance_ms),
                            (st, cfg.status_timeout_ms)):
            lo, hi = np.searchsorted(stamps, [start, stop])
            if hi == lo or np.diff(np.r_[start, stamps[lo:hi], stop]).max() > tol*1e6:
                good = False
        angles = q[slice(*np.searchsorted(jt, [window, stop]))]
        widths = width[slice(*np.searchsorted(gt, [window, stop]))]
        good &= not faults[slice(*np.searchsorted(st, [start, stop]))].any()
        good &= (len(angles) >= 2 and len(widths) >= 2 and np.ptp(widths) <= cfg.idle_threshold
                 and np.ptp(angles, axis=0).max() <= np.radians(cfg.settle_range_deg)
                 and abs(angles-target[i]).max() <= np.radians(cfg.settle_target_deg))
        rows.append((start, stop, good))
    for field, values in zip(("start_ns", "end_ns", "verified"), zip(*rows)):
        dest[field] = np.array(values, dtype=bool if field == "verified" else np.int64)
    dest.attrs["intervals"] = len(rows)
