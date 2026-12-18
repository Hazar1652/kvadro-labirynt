import csv


def read_route(path, with_fixes=False):
    points, fixes = [], []
    with open(path, encoding="utf-8") as f:
        rows = (line for line in f if line.strip() and not line.lstrip().startswith("#"))
        for i, row in enumerate(csv.DictReader(rows), 1):
            orig = (float(row["dx"]), float(row["dy"]))
            if (row.get("fix_dx") or "").strip():
                fixed = (float(row["fix_dx"]), float(row["fix_dy"]))
                fixes.append((i, orig, fixed))
                points.append(fixed)
            else:
                points.append(orig)
    if len(points) < 4:
        raise ValueError(f"{path}: у маршруті {len(points)} точок, потрібно не менше 4")
    return (points, fixes) if with_fixes else points


def to_world(offsets, x0, y0):
    return [(x0 - dx, y0 - dy) for dx, dy in offsets]
