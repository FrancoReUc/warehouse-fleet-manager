"""Random task sequences per fault case, in parallel.  PYTHONPATH=. python3 scripts/stress.py"""
import argparse
from concurrent.futures import ProcessPoolExecutor

from fleet.sim import run

CASES = {"normal": {}, "aisle closed": {"close_at": 15.0}, "vehicle dies": {"fail_at": 45.0},
         "both": {"close_at": 15.0, "fail_at": 45.0}}


def one(job):
    case, seed = job
    return case, seed, run(seed=seed, limit=600.0, **CASES[case])


if __name__ == "__main__":
    p = argparse.ArgumentParser()
    p.add_argument("--first", type=int, default=0)
    p.add_argument("--runs", type=int, default=100)
    p.add_argument("--workers", type=int, default=10)
    a = p.parse_args()
    jobs = [(c, s) for c in CASES for s in range(a.first, a.first + a.runs)]
    with ProcessPoolExecutor(a.workers) as pool:
        results = list(pool.map(one, jobs, chunksize=4))
    for case in CASES:
        ks = [(s, k) for c, s, k in results if c == case]
        done = sorted(k["done"] for _, k in ks)
        bad = [(s, k["done"], k["unexplained"]) for s, k in ks if k["unexplained"]]
        print(f"{case:13s} clean {len(ks) - len(bad)}/{len(ks)}  delivered median "
              f"{done[len(done) // 2]} min {done[0]}  min gap {min(k['min_gap_m'] for _, k in ks)}"
              f"  stuck {bad[:6]}")
