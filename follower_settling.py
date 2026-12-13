"""仅检查有历史广播目标的停发段。没有目标时不推断主臂姿态。"""
import numpy as np

from collection_timing import arm_error, stamp_ns


def settling_evidence(args, raw, side, front, samples):
    """对已结束或录制截止的停发段，用末段静止反馈反查最后一次明显运动。"""
    settled = np.zeros(len(front), bool)
    moving = np.zeros(len(front), bool)
    grip_mm = np.full(len(front), np.nan)
    result = moving, settled, grip_mm
    leaders = (raw or {}).get(f"leader_arm_{side}", [])
    key = f"follower_arm_{side}"
    followers = (raw or {}).get(key, [])
    if not leaders or not followers or not len(samples):
        return result
    t = np.array([stamp_ns(x) for x in leaders], dtype=np.int64)
    s = np.array([stamp_ns(x) for x in followers], dtype=np.int64)
    status = np.asarray(samples, dtype=np.int64)
    ends = np.minimum(np.r_[t[1:], s[-1]+1], s[-1]+1)
    for i in np.flatnonzero(ends-t >= args.settle_min_ms*1e6):
        a, b = t[i], ends[i]
        lo, mid, hi = np.searchsorted(s, [a, b-round(args.settle_window_ms*1e6), b])
        j, k = np.searchsorted(status[:,0], [a, b])
        if (hi-mid < 2 or j == k or status[j:k,1:].any()
                or np.diff(np.r_[a, status[j:k,0], b]).max() > args.status_timeout_ms*1e6
                or np.diff(np.r_[a, s[lo:hi], b]).max() > args.sync_tolerance_ms*1e6
                or arm_error("leader", leaders[i]) or any(arm_error(key, m) for m in followers[lo:hi])):
            continue
        q = np.array([m.position for m in followers[lo:hi]])
        err = np.abs(q-leaders[i].position)
        # 后缀峰峰值避免把关节仍在缓慢靠近目标的整个过程标成等待。
        rev = q[::-1]
        span = (np.maximum.accumulate(rev, axis=0)-np.minimum.accumulate(rev, axis=0))[::-1]
        good = ((span[:,:6].max(axis=1) <= np.radians(args.settle_range_deg))
                & (span[:,6] <= args.idle_threshold)
                & (err[:,:6].max(axis=1) <= np.radians(args.settle_target_deg)))
        start = np.flatnonzero(~good)
        first = lo + (start[-1]+1 if len(start) else 0)
        if first > mid:
            continue
        begin, stop, end = np.searchsorted(front, [a, s[first], b])
        moving[begin:stop] = True
        settled[stop:end] = True
        grip_mm[begin:end] = err[mid-lo:,6].max()*1000
    return result
