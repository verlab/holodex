#!/usr/bin/env python3
"""results.jsonl from run_bench.sh -> markdown table (latencies in ms).

  python summarize.py results.jsonl
"""
import json
import sys

LABEL = {"student6_mlp_gicp": "A mlp h16", "student6_gru_gicp": "B gru", "student6_tf_gicp": "C tf h16",
         "student6_tf_gicp_h32": "C tf h32", "student7_tf_gicp_v2": "student7 tf h32", "student6_tfd": "D tfd h16"}


def row(r, key="step", extra=""):
    s = r[key]
    name = LABEL.get(r["model"], r["model"])
    if r["graph"] == "gru_step":
        name += " (passo, estado)"
    elif r["arch"] == "gru":
        name += " (janela 16)"
    tag = ",".join(t for t in (r["tag"], extra) if t and t != "window")
    return (f"| {name} | {r['threads']}{' ' + tag if tag else ''} | {s['med']:.3f} | {s['p95']:.3f} | {s['p99']:.3f} | "
            f"{s['max']:.2f} | {r['cpu_pct']:.1f} | {r['rss_mb']:.0f} | {r['overruns']} |")


def main():
    rs = [json.loads(line) for line in open(sys.argv[1]) if line.startswith("{")]
    print("| modelo | threads | mediana | p95 | p99 | máx | CPU % | RSS MB | > 20 ms |")
    print("|---|---|---|---|---|---|---|---|---|")
    for r in rs:
        print(row(r))
        if r["arch"] == "tfd":
            print(row(r, "step_frame", "passo c/ quadro"))
    print()
    print("| D tfd: parte | threads | mediana | p95 | p99 | máx |")
    print("|---|---|---|---|---|---|")
    for r in rs:
        if r["arch"] == "tfd":
            for k in ("policy", "cnn"):
                s = r[k]
                print(f"| {k} {r['tag']} | {r['threads']} | {s['med']:.3f} | {s['p95']:.3f} | {s['p99']:.3f} | "
                      f"{s['max']:.2f} |")


if __name__ == "__main__":
    main()
