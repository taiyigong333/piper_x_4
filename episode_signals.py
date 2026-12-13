"""组帧前的独立 ROS 序列，以及不修改原始目标的等待标注。"""
import numpy as np

from follower_settling import settling_evidence
from collection_timing import arm_error, stamp_ns
from hdf5_layout import ARM_SIDES, ARM_WIDTH


def write_raw(root, raw, sides):
    """每个话题独立计时，不补点，不按视频帧数截断。"""
    for name, stamps in raw.items():
        if name.startswith("img_"):
            ds = root.create_dataset(f"raw/cameras/{name}/timestamps_ns", data=stamps, dtype="i8")
            ds.attrs["source"] = "ROS header before deduplication and alignment"
    for side in sides:
        for name, role in ((f"leader_arm_{side}", "leader"),
                           (f"follower_arm_{side}", "follower"),
                           (f"follower_arm_{side}_pose", "pose")):
            if name not in raw:
                continue
            rows = raw[name]
            group = root.create_group(f"raw/{side}/{role}")
            group.attrs["source"] = "ROS callback" if role == "pose" else "ROS header"
            group["timestamps_ns"] = np.asarray([stamp_ns(m) for m in rows], dtype=np.int64)
            valid = np.array([not arm_error(name, m) for m in rows], dtype=bool)
            group["valid"] = valid
            if role == "pose":
                # 位姿话题没有独立的夹爪反馈，不拼另一时刻的位置。
                group["eef_pose"] = np.asarray([
                    [m.x, m.y, m.z, m.roll, m.pitch, m.yaw] for _, m in rows
                ], dtype=np.float64).reshape(-1, 6)
                continue
            fields = {"position": "qpos", "effort": "effort"}
            if role == "follower":
                fields["velocity"] = "qvel"
            for attr, field in fields.items():
                values = np.full((len(rows), ARM_WIDTH), np.nan)
                for i, msg in enumerate(rows):
                    data = getattr(msg, attr)
                    if len(data) == ARM_WIDTH:
                        values[i] = data
                group[field] = values


def healthy_status(samples, front, tolerance_ns):
    """状态话题无 header，检查最近的回调以及两帧间的故障。"""
    stamps = np.asarray([row[0] for row in samples], dtype=np.int64)
    healthy = np.zeros(len(front), dtype=bool)
    if not len(stamps):
        return healthy
    faults = np.cumsum([0] + [int(status != 0 or code != 0) for _, status, code in samples])
    end = np.searchsorted(stamps, front, side="right")
    for i, j in enumerate(end):
        if j and front[i] - stamps[j-1] <= tolerance_ns:
            start = min(j-1, end[i-1]) if i else j-1
            healthy[i] = faults[j] == faults[start]
    return healthy


def verified_gaps(args, observations, raw, side, offset, samples):
    """视频间隔过大时，只接受由持续高频静止反馈覆盖的区间。"""
    times = np.asarray([o["timestamps"]["img_front"] for o in observations], dtype=np.int64)
    verified = np.zeros(len(times), dtype=bool)
    gaps = np.flatnonzero(np.diff(times) > 1.5e9/args.frame_rate)
    if not len(gaps) or not raw:
        return verified
    key = f"follower_arm_{side}"
    rows = raw.get(key, [])
    stamps = np.asarray([stamp_ns(m) for m in rows], dtype=np.int64)
    leader = np.asarray([stamp_ns(m) for m in raw.get(f"leader_arm_{side}", [])], dtype=np.int64)
    status_ns = np.asarray([x[0] for x in samples], dtype=np.int64)
    for i in gaps:
        a, b = times[i:i+2]
        # 缺口内若曾出现主臂指令、状态中断或关节漂移，不推断为连续等待。
        if np.searchsorted(leader, b) != np.searchsorted(leader, a, side="right"):
            continue
        st = status_ns[slice(*np.searchsorted(status_ns, [a, b]))]
        if not len(st) or np.max(np.diff(np.r_[a, st, b])) > args.status_timeout_ms*1e6:
            continue
        lo, hi = np.searchsorted(stamps, [a, b])
        if hi-lo < 2 or np.max(np.diff(np.r_[a, stamps[lo:hi], b])) > args.sync_tolerance_ms*1e6:
            continue
        if any(arm_error(key, msg) for msg in rows[lo:hi]):
            continue
        block = slice(offset, offset+ARM_WIDTH)
        positions = np.array([observations[i]["qpos"][block], *(m.position for m in rows[lo:hi]),
                              observations[i+1]["qpos"][block]])
        verified[i] = np.all(np.ptp(positions, axis=0) <= args.idle_threshold)
    return verified


def classify_wait(args, observations, side, offset, healthy, verified):
    """离线确认持续静止区间，回标到静止起点。单帧缺失不能直接推断意图。"""
    times = [o["timestamps"]["img_front"] for o in observations]
    wait = np.zeros(len(times), dtype=bool)
    leader = f"leader_arm_{side}"
    start = None
    for i, obs in enumerate(observations):
        errors = obs["errors"]
        q = obs["qpos"][offset:offset+ARM_WIDTH]
        eligible = (healthy[i] and errors.get(leader) in ("missing", "out_of_sync")
                    and leader not in obs.get("future_streams", ())
                    and f"follower_arm_{side}" not in errors
                    and f"follower_arm_{side}_pose" not in errors and np.isfinite(q).all())
        if not eligible:
            start = None
            continue
        if (start is None or (not verified[i-1] and not 0 < times[i]-times[i-1] <= 1.5e9/args.frame_rate)
                or np.max(np.abs(q-anchor)) > args.idle_threshold):
            start, anchor = i, q.copy()
        if times[i] - times[start] >= args.wait_seconds * 1e9:
            if not wait[i-1]:
                wait[start:i] = True
            wait[i] = True
    return wait


def label_episode(args, observations, status, raw):
    front = np.asarray([o["timestamps"]["img_front"] for o in observations], dtype=np.int64)
    labels = {}
    for index, side in enumerate(ARM_SIDES[args.side]):
        healthy = healthy_status(status.get(side, []), front, args.status_timeout_ms * 1e6)
        verified = verified_gaps(args, observations, raw, side, index*ARM_WIDTH, status.get(side, []))
        wait = classify_wait(args, observations, side, index*ARM_WIDTH, healthy, verified)
        moving, settled, grip_mm = settling_evidence(args, raw, side, front, status.get(side, []))
        # 消息恢复时，队列中未来目标不能当作本帧动作。只用已结束区间的独立反馈证据。
        leader = f"leader_arm_{side}"
        eligible = healthy & np.array([
            o["errors"].get(leader) in ("missing", "out_of_sync")
            and f"follower_arm_{side}" not in o["errors"]
            and f"follower_arm_{side}_pose" not in o["errors"] for o in observations])
        moving &= eligible
        settled &= eligible
        wait = (wait | settled) & ~moving
        labels[side] = (healthy, wait, verified, (moving, settled, grip_mm))
    return labels


def write_training(root, args, observations, labels, status):
    """动作按下一观测配对，等待标记不参与主从来源选择。"""
    root["action_raw"] = root["action"]  # 硬链接保证原始动作只有一份
    root["action_joint_raw"] = root["action"]
    training = root["action_joint_raw"][:]
    # 训练动作以下一组为准。隔离文件的末行无下一组，保留缺失。
    eef = np.full_like(training, np.nan)
    for i, nxt in enumerate(observations[1:len(training)+1]):
        eef[i] = nxt["leader/eef_pose"]
    root["action_eef_raw"] = eef
    root.attrs["action_schema"] = "next_joint_eef_v1"
    size = len(training)
    continuous = root["valid/continuous"][:]
    group = root.create_group("status")
    for field in ("settle_min_ms", "settle_window_ms", "settle_target_deg", "settle_range_deg"):
        group.attrs[field] = getattr(args, field)
    group.attrs["wait_seconds"] = args.wait_seconds
    group.attrs["idle_threshold"] = args.idle_threshold
    group.attrs["status_timeout_ms"] = args.status_timeout_ms
    for index, (side, (healthy, waiting, verified, evidence)) in enumerate(labels.items()):
        offset = index * ARM_WIDTH
        block = slice(offset, offset+ARM_WIDTH)
        sg = group.create_group(side)
        moving, settled, grip_mm = evidence
        sg["is_settling"] = moving[:size]
        sg["settled_at_target"] = settled[:size]
        sg["settle_grip_error_mm"] = grip_mm[:size]
        sg["is_waiting"] = waiting[:size]
        sg["next_is_waiting"] = np.append(waiting[1:], False)[:size]
        sg["feedback_ok"] = healthy[:size]
        sg["verified_static_gap"] = verified[:size]
        samples = status.get(side, [])
        if args.record_raw:
            ds = root.create_dataset(f"raw/{side}/status", data=np.asarray(samples, dtype=np.int64).reshape(-1, 3))
            ds.attrs["columns"] = "callback_ns,arm_status,err_code"
        # 每侧独立选择下一组来源。位姿是独立话题，不能用关节时间冒充位姿时间。
        source = np.zeros(size, dtype=np.uint8)
        pose_source = np.zeros_like(source)
        stamps = np.full(size, -1, dtype=np.int64)
        pose_stamps = stamps.copy()
        for i, nxt in enumerate(observations[1:size+1]):
            times = nxt["timestamps"]
            leader_ns = times[f"leader_arm_{side}"]
            if leader_ns >= 0 and np.isfinite(training[i, block]).all():
                source[i] = pose_source[i] = 1
                stamps[i] = pose_stamps[i] = leader_ns
                continue
            training[i, block] = np.nan
            eef[i, block] = np.nan
            joint_ns = times[f"follower_arm_{side}"]
            pose_ns = times[f"follower_arm_{side}_pose"]
            if joint_ns >= 0 and np.isfinite(nxt["qpos"][block]).all():
                training[i, block] = nxt["qpos"][block]
                stamps[i], source[i] = joint_ns, 2
            # 第七维开口来自关节反馈，缺少它时不能组成完整的末端动作。
            if source[i] == 2 and pose_ns >= 0 and np.isfinite(nxt["eef_pose"][block]).all():
                eef[i, block] = nxt["eef_pose"][block]
                pose_stamps[i], pose_source[i] = pose_ns, 2
        for key, codes, ns in (("joint", source, stamps), ("eef", pose_source, pose_stamps)):
            sg[f"action_{key}_source"] = codes
            sg[f"action_{key}_source"].attrs["codes"] = "0=missing,1=leader_target,2=follower_feedback"
            root[f"timestamps/action_{key}_{side}"] = ns
            root[f"valid/action_{key}_{side}"] = codes != 0
            # 动作数值与是否可用于训练分开判断。保留原有经核验等待的跨帧规则。
            static = (codes == 2) & verified[:size] & sg["next_is_waiting"][:]
            sg[f"training_valid_{key}"] = (codes != 0) & (continuous | static)
        sg["training_timestamp_ns"] = root[f"timestamps/action_joint_{side}"]
        sg["action_source"] = sg["action_joint_source"]
        sg["training_valid"] = sg["training_valid_joint"]
    root["action_joint"] = training
    root["action_eef"] = eef
    root["action_train"] = root["action_joint"]
