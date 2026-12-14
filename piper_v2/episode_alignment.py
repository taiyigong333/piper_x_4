"""V2 离线对齐。所有索引都指向本段原始行，缺口不会缩短网格。"""
import json
from types import SimpleNamespace

import numpy as np
from pyAgxArm.utiles.mdh_kinematics import fk_from_mdh

from hdf5_layout import ARM_SIDES
from piper_v2.episode_quality import camera_quality, fk_quality, settling


def grid(start, end, hz):
    if not 0 < hz <= 1000 or end < start:
        raise ValueError("无效频率或边界")
    k = np.arange((end-start)*hz//10**9+2, dtype=np.int64)
    times = start + (k*10**9+hz//2)//hz
    return times[times <= end]


def match(raw, dest, times, bounds, tolerance=None, camera=False):
    """tolerance=None 仅用于主臂因果保持。最近邻等距取较早者。"""
    index = np.full(len(times), -1, np.int64)
    stamp = np.full_like(index, -1)
    if raw is not None:
        ts = raw["timestamp_ns"][:]
        usable = raw["valid"][:] & (ts >= bounds[0]) & (ts <= bounds[1])
        if "subframe_ns" in raw:
            usable &= raw["subframe_ns"][:].min(axis=1) >= bounds[0]
        for name in ("qpos", "width", "eef_euler", "qvel"):
            if name in raw:
                usable &= np.isfinite(raw[name][:].reshape(len(ts), -1)).all(axis=1)
        rows = np.flatnonzero(usable)
        if len(rows):
            t = ts[rows]
            if (np.diff(t) <= 0).any():
                raise ValueError(f"时间非递增 {raw.name}")
            j = np.searchsorted(t, times, side="right")
            left, right = np.maximum(j-1, 0), np.minimum(j, len(t)-1)
            if tolerance is None:
                pick, good = left, j > 0
            else:
                pick = np.where(abs(times-t[left]) <= abs(t[right]-times), left, right)
                good = abs(t[pick]-times) <= round(tolerance*1e6)
                if camera:
                    # 同一张照片最多用一次，保留偏差更小的匹配。
                    order = np.argsort(abs(t[pick]-times), kind="stable")
                    keep = np.unique(pick[order], return_index=True)[1]
                    good[order[np.setdiff1d(np.arange(len(order)), keep)]] = False
            index[good], stamp[good] = rows[pick[good]], t[pick[good]]
    valid = index >= 0
    dest["raw_index"], dest["valid"] = index, valid
    dest["capture_timestamp_ns" if camera else "timestamp_ns"] = stamp
    dest["age_ns" if tolerance is None else "offset_ns"] = np.where(
        valid, times-stamp if tolerance is None else stamp-times, -1)
    dest.attrs["missing"] = int((~valid).sum())
    if valid.any():
        dest.attrs["abs_ms_p50_p95_p99_max"] = np.percentile(
            abs(times[valid]-stamp[valid])/1e6, [50, 95, 99, 100])
    return index


def take(raw, name, index, width=None):
    out = np.full((len(index), width) if width else len(index), np.nan)
    good = index >= 0
    if good.any():
        out[good] = raw[name][:][index[good]]
    return out


def quaternion(pose):
    out = np.full((len(pose), 7), np.nan)
    valid = np.isfinite(pose).all(axis=1)
    if valid.any():
        out[valid, :3] = pose[valid, :3]
        half = pose[valid, 3:].T/2
        sr, sp, sy = np.sin(half)
        cr, cp, cy = np.cos(half)
        out[valid, 3:] = np.column_stack((sr*cp*cy-cr*sp*sy, cr*sp*cy+sr*cp*sy,
                                         cr*cp*sy-sr*sp*cy, cr*cp*cy+sr*sp*sy))
    return out


def derive(raw, dest, side, mdh):
    for role in ("leader", "follower"):
        source = raw.get(f"{side}/{role}/joint")
        group = dest.create_group(f"{side}/fk/{role}")
        q = source["qpos"][:] if source is not None else np.empty((0, 6))
        valid = np.isfinite(q).all(axis=1)
        if source is not None:
            valid &= source["valid"][:]
        poses = np.full(q.shape, np.nan)
        for i in np.flatnonzero(valid):
            poses[i] = fk_from_mdh(mdh, q[i].tolist())
        group["joint_raw_index"] = np.arange(len(q))
        group["eef_euler"], group["eef_quat"], group["valid"] = poses, quaternion(poses), valid


def health(raw, times, timeout):
    if raw is None:
        return np.zeros(len(times), bool), True
    valid = raw["valid"][:]
    ts = raw["timestamp_ns"][:][valid]
    fault = (raw["arm_status"][:] != 0) | (raw["err_code"][:] != 0)
    if not len(ts):
        return np.zeros(len(times), bool), True
    # 检查网格之间的短故障，避免最近邻恰好跳过故障报文。
    j = np.searchsorted(ts, times, side="right")
    count = np.r_[0, np.cumsum(fault[valid])]
    ok = (j > 0) & (times-ts[np.maximum(j-1, 0)] <= timeout*1e6)
    ok &= count[j] == count[np.minimum(np.maximum(j-1, 0), np.r_[0, j[:-1]])]
    # 整段状态中断属于通信异常，不应以主臂长期保持掩盖。
    gap = np.diff(np.r_[times[0], ts, times[-1]]).max() > timeout*1e6
    return ok, bool(fault.any() or gap)


def align_side(raw, fk, dest, times, bounds, cfg):
    obs = dest.create_group("observations")
    leader = dest.create_group("leader")
    actions = dest.create_group("actions")
    for stream, name, width in (("joint", "qpos", 6), ("gripper", "width", None)):
        source = raw.get("leader/"+stream)
        g = leader.create_group(stream)
        idx = match(source, g, times, bounds)
        g[name] = take(source, name, idx, width)
        actions[stream] = g[name][1:]
        actions[stream+"_raw_index"] = idx[1:]
        actions[stream+"_held"] = (idx[1:] >= 0) & (idx[1:] == idx[:-1])
        actions[stream+"_valid"] = idx[1:] >= 0
        actions[stream+"_timestamp_ns"] = g["timestamp_ns"][1:]
        actions[stream+"_age_ns"] = g["age_ns"][1:]
        if stream == "joint":
            for field, n in (("eef_euler", 6), ("eef_quat", 7)):
                g[field] = take(fk["leader"], field, idx, n)
                actions[field] = g[field][1:]
    actions["valid"] = actions["joint_valid"][:] & actions["gripper_valid"][:]
    actions["target_ns"] = times[1:]
    for stream, fields in (
        ("joint", {"qpos": 6}), ("gripper", {"width": None, "force_feedback": None}),
        ("pose", {"eef_euler": 6}),
        *((f"motor{i}", {"qvel": None, "effort": None}) for i in range(1, 7)),
    ):
        source = raw.get("follower/"+stream)
        group = obs.create_group(stream)
        tol = cfg.pose_tolerance_ms if stream == "pose" else cfg.joint_tolerance_ms
        idx = match(source, group, times, bounds, tol)
        for field, width in fields.items():
            group[field] = take(source, field, idx, width)
        if stream == "joint":
            for field, n in (("eef_euler", 6), ("eef_quat", 7)):
                obs["fk_"+field] = take(fk["follower"], field, idx, n)
        elif stream == "pose":
            group["eef_quat"] = quaternion(group["eef_euler"][:])
    direct, model = obs["pose/eef_quat"][:], obs["fk_eef_quat"][:]
    obs["fk_position_mm"] = np.linalg.norm(direct[:, :3]-model[:, :3], axis=1)*1000
    dot = np.sum(direct[:, 3:]*model[:, 3:], axis=1)
    obs["fk_angle_deg"] = np.degrees(2*np.arccos(np.clip(abs(dot), 0, 1)))
    status = raw.get("follower/status")
    status_group = obs.create_group("status")
    indices = match(status, status_group, times, bounds, cfg.status_timeout_ms)
    for name in ("arm_status", "err_code"):
        status_group[name] = take(status, name, indices)
    healthy, fault = health(raw.get("follower/status"), times, cfg.status_timeout_ms)
    obs["healthy"] = healthy
    ok = healthy[:-1] & healthy[1:] & actions["valid"][:]
    ok &= obs["gripper/valid"][:-1] & obs["joint/valid"][:-1]
    dest["training_valid_joint"] = ok
    dest["training_valid_eef"] = ok & obs["pose/valid"][:-1] & np.isfinite(actions["eef_euler"][:]).all(1)
    return fault


def alignment(root, hz, output=None):
    if root.attrs.get("schema_version") != 2 or not root.attrs.get("raw_complete"):
        raise ValueError("仅支持完整 V2 原始文件")
    out = root if output is None else output
    cfg = SimpleNamespace(**json.loads(root["metadata/config_json"].asstr()[()]))
    if cfg.side != "right" or len(cfg.camera_names) != 2:
        raise ValueError("当前 V2 限右侧双相机")
    meta = root["metadata"].attrs
    bounds = int(meta["start_ns"]), int(meta["end_ns"])
    times = grid(*bounds, hz)
    raw = root["raw"]
    aligned = out.create_group(f"aligned/{hz}hz")
    aligned["timestamps_ns"] = times
    common = np.ones(len(times), bool)
    errors = []
    for camera in cfg.camera_names:
        src = raw.get("cameras/"+camera)
        group = aligned.create_group("cameras/"+camera)
        idx = match(src, group, times, bounds, cfg.camera_tolerance_ms, camera=True)
        camera_quality(raw, camera, group, out.create_group("quality/cameras/"+camera))
        common &= idx >= 0
        if src is not None and "metadata_index" in out["quality/cameras/"+camera]:
            frame = out["quality/cameras/"+camera+"/frame_number"][:]
            if (np.diff(frame[frame >= 0]) < 0).any():
                errors.append(camera+":frame_counter_reset")
        if src is None or not (idx >= 0).any():
            errors.append(camera+":missing")
    derived = out.create_group("derived")
    mdh = cfg.mdh
    derived.attrs.update(mdh=mdh, convention="PIPER_X base to flange, m rad xyz extrinsic XYZW")
    joint, eef = common[:-1].copy(), common[:-1].copy()
    for side in ARM_SIDES[cfg.side]:
        derive(raw, derived, side, mdh)
        if side not in raw:
            raise ValueError("缺少整侧数据 "+side)
        dest = aligned.create_group(side)
        if align_side(raw[side], derived[side+"/fk"], dest, times, bounds, cfg):
            errors.append(side+":status_fault")
        check = out.create_group("quality/"+side)
        fk_quality(raw[side], derived[side+"/fk/follower"], check.create_group("fk"))
        settling(raw[side], check.create_group("settling"), cfg, bounds[1])
        for key in ("joint", "gripper", "pose"):
            stream = raw.get(side+"/follower/"+key)
            if stream is not None:
                source = stream["timestamp_ns"][:][stream["valid"][:]]
                if np.diff(np.r_[bounds[0], source, bounds[1]]).max() > cfg.status_timeout_ms*1e6:
                    errors.append(side+":"+key+"_outage")
        joint &= dest["training_valid_joint"][:]
        eef &= dest["training_valid_eef"][:]
        for key in ("joint", "gripper", "pose"):
            if not dest[f"observations/{key}/valid"][:].any():
                errors.append(side+":"+key+"_missing")
    if not joint.any():
        errors.append("no_valid_pair")
    out.attrs.update(quarantined=bool(errors), error_types=",".join(errors))
    aligned["training_valid_joint"] = joint & (not errors)
    aligned["training_valid_eef"] = eef & (not errors)
    out.flush()
    out.attrs["aligned_complete"] = True
    return aligned
