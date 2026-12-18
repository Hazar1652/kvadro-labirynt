import math


def first_of(events, name):
    return next((e for e in events if e.get("event") == name), None)


def travelled(track, t_from, t_to):
    total, prev = 0.0, None
    for t, x, y, *_ in track:
        if t < t_from or t > t_to:
            continue
        if prev is not None:
            total += math.hypot(x - prev[0], y - prev[1])
        prev = (x, y)
    return total


def summarize(track, events, plans, clearance):
    takeoff = first_of(events, "takeoff_request")
    airborne = first_of(events, "airborne")
    finished = first_of(events, "finished")
    t_begin = takeoff["bag_t"] if takeoff else 0.0
    t_end = finished["bag_t"] if finished else (track[-1][0] if track else 0.0)
    t_air = airborne["bag_t"] if airborne else t_begin

    initial = [p for p in plans if p.get("reason") == "goal" and p.get("found")]
    replans = [p for p in plans if p.get("reason") in ("map", "lidar") and p.get("found")]
    flying = [d for t, d in clearance if t_air <= t <= t_end and math.isfinite(d)]
    points = finished.get("points", []) if finished else []
    errors = [p["error"] for p in points]

    return {
        "success": bool(finished and finished.get("success")),
        "points_reached": len(points),
        "planned_length": round(sum(p["length"] for p in initial), 2),
        "travelled": round(travelled(track, t_air, t_end), 2),
        "planning_ms_total": round(sum(p["total_ms"] for p in initial + replans), 1),
        "planning_ms_mean": round(sum(p["total_ms"] for p in initial) / len(initial), 1)
        if initial else None,
        "expanded": sum(p["expanded"] for p in initial),
        "straight": sum(p["straight"] for p in initial),
        "diagonal": sum(p["diagonal"] for p in initial),
        "turns": sum(p["turns"] for p in initial),
        "passes": [p["passes"] for p in initial],
        "replans": len(replans),
        "mission_time": round(t_end - t_begin, 1),
        "min_distance": round(min(flying), 3) if flying else None,
        "max_error": max(errors) if errors else None,
        "mean_error": round(sum(errors) / len(errors), 3) if errors else None,
        "errors": errors,
    }
