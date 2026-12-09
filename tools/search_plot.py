#!/usr/bin/env python3
"""
search_plot.py - graf drahy hlavy pri vyhladavani

Pouzitie (search_path.csv vytvori: test_search path 20 10):
  python search_plot.py search_path.csv --src 20 10
"""
import argparse
import csv

import matplotlib.pyplot as plt

NAMES = {1: "kruh", 2: "raster", 3: "navrat", 4: "najdeny", 5: "koniec"}

ap = argparse.ArgumentParser()
ap.add_argument("csv")
ap.add_argument("--src", nargs=2, type=float, metavar=("PAN", "TILT"))
args = ap.parse_args()

with open(args.csv, newline="") as f:
    rows = list(csv.DictReader(f))

for state, name in NAMES.items():
    pts = [r for r in rows if int(r["state"]) == state]
    if pts:
        plt.plot([float(r["pan"]) for r in pts], [float(r["tilt"]) for r in pts], ".", ms=3, label=name)
plt.plot(float(rows[0]["pan"]), float(rows[0]["tilt"]), "ks", label="posledna poloha")
if args.src:
    plt.plot(*args.src, "*", ms=15, color="gold", markeredgecolor="k", label="zdroj")

plt.title(f"Vyhladavanie, trvanie {int(rows[-1]['t_ms']) / 1000:.2f} s")
plt.xlabel("pan [deg]")
plt.ylabel("tilt [deg]")
plt.xlim(0, 180)
plt.ylim(-5, 95)
plt.grid(alpha=0.3)
plt.legend(fontsize=8)
plt.show()