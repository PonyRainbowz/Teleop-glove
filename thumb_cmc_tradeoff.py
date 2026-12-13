"""Trade-off table: each 1-axis layout at magnet distance r = 8/14/20 mm, gap >= 4 + r sin10 (no collision when the thumb closes in)."""
import sys, math, json; sys.path.insert(0, __import__('os').path.dirname(__import__('os').path.abspath(__file__)))
import thumb_cmc_explore as X
out = []
for k in ("A", "D", "D2", "E", "F", "G"):
    desc, fn = X.LAYOUTS[k]
    for r in (8, 14, 20):
        gmin = 4.0 + r * math.sin(math.radians(10))
        gaps = [round(gmin + d, 1) for d in (0, 1, 2, 3, 4, 6)]
        best = max(((X.evaluate(fn(r, g))["usable"], g) for g in gaps))
        res = X.evaluate(fn(r, best[1]), full=True)
        out.append(dict(layout=k, r=r, gap=best[1], **res))
        print(f"{k:3s} r={r:2d} gap={best[1]:4.1f} usable={res['usable']:4.0%} maxB={res['maxB']:5.0f} "
              f"noise={res['noise_theta']:.1f}/{res['noise_phi']:.1f} earth={res['earth']:.1f} slip={res['slip']:.1f}")
json.dump(out, open(__import__('os').path.join(__import__('os').path.dirname(__import__('os').path.abspath(__file__)), 'out', 'thumb_cmc_tradeoff.json'), 'w'), indent=1)
