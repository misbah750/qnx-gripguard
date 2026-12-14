"""Per-run safety and efficiency metrics (proposal section 13, SRS GG-T-xxx)."""
from __future__ import annotations

from typing import Dict, Optional

import numpy as np

from gripguard_bridge import protocol as P

LANE_HALF_WIDTH = 3.5
SPIN_BETA = 0.35
DT = 0.02


def compute_metrics(sc, s: Dict[str, np.ndarray], status: str, event_s: Optional[float]) -> Dict[str, float]:
    if not s:
        return {"status": status}
    lat, beta = np.abs(s["lat"]), np.abs(s["beta"])
    util = np.maximum(s["util_f"], s["util_r"])
    departed = bool(np.any(lat > LANE_HALF_WIDTH))
    spun = bool(np.any(beta > SPIN_BETA))
    loss = departed or spun or status == "crash"
    dec = s["decision"]
    guarded = dec >= 0
    n_g = max(1, int(np.sum(guarded)))
    m = {
        "status": status,
        "loss_of_control": int(loss),
        "road_departure": int(departed),
        "max_abs_lateral_m": float(np.max(lat)),
        "max_abs_sideslip_deg": float(np.degrees(np.max(beta))),
        "time_at_friction_limit_s": float(np.sum(util > 0.97) * DT),
        "duration_s": float(s["t"][-1] + DT),
        "distance_m": float(s["s"][-1]),
        "mean_speed_mps": float(np.mean(s["v"])),
        "peak_g": float(np.max(s["g_total"])),
        "constrain_pct": float(100.0 * np.sum(dec == 1) / n_g) if np.any(guarded) else 0.0,
        "reject_pct": float(100.0 * np.sum(dec == 2) / n_g) if np.any(guarded) else 0.0,
        "mrm_pct": float(100.0 * np.sum(dec == 3) / n_g) if np.any(guarded) else 0.0,
        "bridge_fallback_cycles": int(np.sum(s["bridge_fallback"])),
    }
    if np.any(guarded):
        ex = s["exec_us"][guarded]
        m["guardian_exec_p99_us"] = float(np.percentile(ex, 99))
        m["guardian_exec_max_us"] = float(np.max(ex))
        reasons = s["reasons"][guarded].astype(np.int64)
        seen = int(np.bitwise_or.reduce(reasons)) if len(reasons) else 0
        m["reasons_seen"] = " ".join(P.reasons_to_names(seen))
        mu_safe, mu_true = s["mu_safe"][guarded], s["mu_true"][guarded]
        ok = ~np.isnan(mu_safe)
        if np.any(ok):
            over = mu_safe[ok] - mu_true[ok]
            m["mu_safe_over_true_max"] = float(np.max(over))  # > 0: the estimate was optimistic
            m["time_mu_optimistic_s"] = float(np.sum(over > 0.02) * DT)
        states = s["state"][guarded].astype(int)
        m["states_seen"] = " ".join(P.STATES[i] for i in sorted(set(states.tolist())) if 0 <= i < len(P.STATES))
    if event_s is not None:
        m["stopping_distance_m"] = float(s["s"][-1] - event_s)
    return m
