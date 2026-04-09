#!/usr/bin/env python3
"""
tests/test_planning.py
======================
Generate a random 2-D map, run PRM path planning, apply path shortcutting,
and save publication-quality graphics.

Usage
-----
    python tests/test_planning.py               # uses a random seed
    python tests/test_planning.py --seed 42     # reproducible run
    python tests/test_planning.py --seed 42 \\
        --n-samples 400 --radius 1.8 \\
        --n-obstacles 7 --output-dir results/

Command-line arguments
----------------------
--seed          int   Random seed (optional; omit for true randomness)
--n-samples     int   Number of PRM samples  (default: 350)
--radius        float PRM connection radius  (default: 1.5)
--n-obstacles   int   Number of triangular obstacles (default: 5)
--width         float Workspace width  (default: 10.0)
--height        float Workspace height (default: 6.0)
--max-shortcut  int   Shortcutting iterations (default: 300)
--output-dir    str   Directory for output images (default: outputs/)
"""

import argparse
import os
import sys
import time

import numpy as np
import matplotlib
matplotlib.use("Agg")          # non-interactive backend
import matplotlib.pyplot as plt
import matplotlib.patches as mpatches

# ── make the package importable when run from the repo root ──────────────────
sys.path.insert(0, os.path.join(os.path.dirname(__file__), ".."))

from prm_planner import Environment, PRM, shortcut_path, path_length


# ─────────────────────────────────────────────────────────────────────────────
# Helpers
# ─────────────────────────────────────────────────────────────────────────────

PALETTE = {
    "bg":       "#f0f4f8",
    "obstacle": "#3a3f5c",
    "edge":     "#aab4c8",
    "node":     "#5b7fa6",
    "prm_path": "#e05c2a",
    "sc_path":  "#2ab85a",
    "start":    "#28c76f",
    "goal":     "#e83e3e",
}


def _apply_style(ax, title: str):
    ax.set_title(title, fontsize=12, fontweight="bold", pad=8)
    ax.set_xlabel("x", fontsize=10)
    ax.set_ylabel("y", fontsize=10)
    ax.tick_params(labelsize=8)
    for spine in ax.spines.values():
        spine.set_linewidth(1.2)


def save_fig(fig, path: str):
    fig.savefig(path, dpi=150, bbox_inches="tight", facecolor="white")
    plt.close(fig)
    print(f"  Saved → {path}")


# ─────────────────────────────────────────────────────────────────────────────
# Plot 1: Empty map
# ─────────────────────────────────────────────────────────────────────────────

def plot_map(env: Environment, seed, output_dir: str):
    fig, ax = plt.subplots(figsize=(8, 5))
    env.plot(ax=ax)
    _apply_style(ax, f"Random 2-D Map  (seed={seed})")
    ax.set_facecolor(PALETTE["bg"])
    save_fig(fig, os.path.join(output_dir, "01_map.png"))


# ─────────────────────────────────────────────────────────────────────────────
# Plot 2: PRM roadmap (nodes + edges, no path)
# ─────────────────────────────────────────────────────────────────────────────

def plot_roadmap(env: Environment, planner: PRM, seed, output_dir: str):
    fig, ax = plt.subplots(figsize=(8, 5))
    env.plot(ax=ax)
    planner.plot_roadmap(ax=ax)
    _apply_style(ax, f"PRM Roadmap  (seed={seed}, {planner.n_samples} samples)")
    node_patch = mpatches.Patch(color=PALETTE["node"], label="Roadmap nodes")
    edge_patch = mpatches.Patch(color=PALETTE["edge"], label="Roadmap edges")
    ax.legend(handles=[node_patch, edge_patch], fontsize=8, loc="upper right")
    save_fig(fig, os.path.join(output_dir, "02_roadmap.png"))


# ─────────────────────────────────────────────────────────────────────────────
# Plot 3: PRM path (roadmap + highlighted path)
# ─────────────────────────────────────────────────────────────────────────────

def plot_prm_path(env: Environment, planner: PRM, path, query, seed, output_dir: str):
    x_start, y_start, x_goal, y_goal = query
    fig, ax = plt.subplots(figsize=(8, 5))
    env.plot(ax=ax)
    planner.plot_roadmap(ax=ax)
    if path:
        planner.plot_path(path, ax=ax, color=PALETTE["prm_path"],
                          linewidth=2.8, label=f"PRM path  (len={path_length(path):.2f})")
    env.plot_query(x_start, y_start, x_goal, y_goal, ax=ax)
    _apply_style(ax, f"PRM Path  (seed={seed})")
    ax.legend(fontsize=8, loc="upper right")
    save_fig(fig, os.path.join(output_dir, "03_prm_path.png"))


# ─────────────────────────────────────────────────────────────────────────────
# Plot 4: Shortcutted path (clean, no roadmap clutter)
# ─────────────────────────────────────────────────────────────────────────────

def plot_shortcut_path(env: Environment, planner: PRM, path, sc_path, query,
                       seed, output_dir: str):
    x_start, y_start, x_goal, y_goal = query
    fig, ax = plt.subplots(figsize=(8, 5))
    env.plot(ax=ax)
    if path:
        planner.plot_path(path, ax=ax, color=PALETTE["prm_path"],
                          linewidth=2.0, label=f"PRM path  ({path_length(path):.2f} m)",
                          zorder=5)
    if sc_path:
        planner.plot_path(sc_path, ax=ax, color=PALETTE["sc_path"],
                          linewidth=2.8, label=f"Shortcut  ({path_length(sc_path):.2f} m)",
                          zorder=6)
    env.plot_query(x_start, y_start, x_goal, y_goal, ax=ax)
    _apply_style(ax, f"PRM + Shortcutting  (seed={seed})")
    ax.legend(fontsize=8, loc="upper right")
    save_fig(fig, os.path.join(output_dir, "04_shortcut_path.png"))


# ─────────────────────────────────────────────────────────────────────────────
# Plot 5: Side-by-side comparison
# ─────────────────────────────────────────────────────────────────────────────

def plot_comparison(env: Environment, planner: PRM, path, sc_path, query,
                    seed, output_dir: str):
    x_start, y_start, x_goal, y_goal = query
    fig, axes = plt.subplots(1, 2, figsize=(14, 5))
    fig.suptitle(f"PRM vs Shortcutted Path  (seed={seed})",
                 fontsize=13, fontweight="bold")

    for ax in axes:
        env.plot(ax=ax)
        env.plot_query(x_start, y_start, x_goal, y_goal, ax=ax)

    if path:
        planner.plot_path(path, ax=axes[0], color=PALETTE["prm_path"],
                          linewidth=2.8,
                          label=f"PRM path  ({path_length(path):.2f} m)")
    _apply_style(axes[0], "Before shortcutting")
    axes[0].legend(fontsize=8)

    if sc_path:
        planner.plot_path(sc_path, ax=axes[1], color=PALETTE["sc_path"],
                          linewidth=2.8,
                          label=f"Shortcut  ({path_length(sc_path):.2f} m)")
    _apply_style(axes[1], "After shortcutting")
    axes[1].legend(fontsize=8)

    plt.tight_layout()
    save_fig(fig, os.path.join(output_dir, "05_comparison.png"))


# ─────────────────────────────────────────────────────────────────────────────
# Main
# ─────────────────────────────────────────────────────────────────────────────

def parse_args():
    p = argparse.ArgumentParser(
        description=__doc__,
        formatter_class=argparse.RawDescriptionHelpFormatter,
    )
    p.add_argument("--seed",         type=int,   default=None,
                   help="Random seed (omit for true randomness)")
    p.add_argument("--n-samples",    type=int,   default=150,
                   help="PRM sample count (default: 150)")
    p.add_argument("--radius",       type=float, default=1.5,
                   help="PRM connection radius (default: 1.5)")
    p.add_argument("--n-obstacles",  type=int,   default=5,
                   help="Number of triangular obstacles (default: 5)")
    p.add_argument("--width",        type=float, default=10.0,
                   help="Workspace width (default: 10.0)")
    p.add_argument("--height",       type=float, default=10.0,
                   help="Workspace height (default: 10.0)")
    p.add_argument("--max-shortcut", type=int,   default=300,
                   help="Shortcutting iterations (default: 300)")
    p.add_argument("--output-dir",   type=str,   default="outputs",
                   help="Output directory for images (default: outputs/)")
    return p.parse_args()


def main():
    args = parse_args()

    # ── seed ─────────────────────────────────────────────────────────────────
    seed = args.seed if args.seed is not None else int(time.time()) % 100_000
    np.random.seed(seed)
    print(f"\n{'='*55}")
    print(f"  PRM Planner Test   seed={seed}")
    print(f"{'='*55}")

    # ── output directory ─────────────────────────────────────────────────────
    os.makedirs(args.output_dir, exist_ok=True)

    # ── build environment ─────────────────────────────────────────────────────
    print(f"\n[1/5] Building environment "
          f"({args.width}×{args.height}, {args.n_obstacles} obstacles) …")
    env = Environment(args.width, args.height, args.n_obstacles)

    # ── random query ──────────────────────────────────────────────────────────
    query = env.random_query()
    if query is None:
        print("  ERROR: Could not find a collision-free start/goal pair.")
        print("  Try reducing --n-obstacles or changing --seed.")
        sys.exit(1)
    x_start, y_start, x_goal, y_goal = query
    print(f"  Start : ({x_start:.2f}, {y_start:.2f})")
    print(f"  Goal  : ({x_goal:.2f},  {y_goal:.2f})")

    # ── plot 1: map ───────────────────────────────────────────────────────────
    print("\n[2/5] Plotting map …")
    plot_map(env, seed, args.output_dir)

    # ── build PRM ─────────────────────────────────────────────────────────────
    print(f"\n[3/5] Building PRM roadmap "
          f"(n_samples={args.n_samples}, radius={args.radius}) …")
    planner = PRM(env,
                  n_samples=args.n_samples,
                  connection_radius=args.radius)
    t0 = time.perf_counter()
    planner.build()
    t_build = time.perf_counter() - t0
    print(f"  Roadmap built in {t_build:.3f}s  "
          f"({len(planner.nodes)} nodes, {planner.graph.number_of_edges()} edges)")

    plot_roadmap(env, planner, seed, args.output_dir)

    # ── PRM query ─────────────────────────────────────────────────────────────
    print(f"\n[4/5] Querying PRM …")
    t0 = time.perf_counter()
    path = planner.query(x_start, y_start, x_goal, y_goal)
    t_query = time.perf_counter() - t0

    if path is None:
        print("  WARNING: No path found. Try --n-samples or --radius.")
        print("  Generating map-only graphics.")
        plot_prm_path(env, planner, None, query, seed, args.output_dir)
        plot_shortcut_path(env, planner, None, None, query, seed, args.output_dir)
        plot_comparison(env, planner, None, None, query, seed, args.output_dir)
    else:
        prm_len = path_length(path)
        print(f"  Path found in {t_query:.3f}s  "
              f"({len(path)} waypoints, length={prm_len:.3f})")
        plot_prm_path(env, planner, path, query, seed, args.output_dir)

        # ── shortcutting ──────────────────────────────────────────────────────
        print(f"\n[5/5] Shortcutting path (max_iter={args.max_shortcut}) …")
        t0 = time.perf_counter()
        sc_path = shortcut_path(env, path,
                                max_iter=args.max_shortcut,
                                seed=seed)
        t_sc = time.perf_counter() - t0
        sc_len = path_length(sc_path)
        reduction = 100.0 * (1.0 - sc_len / prm_len) if prm_len > 0 else 0.0
        print(f"  Done in {t_sc:.3f}s  "
              f"({len(sc_path)} waypoints, length={sc_len:.3f}, "
              f"reduction={reduction:.1f}%)")

        plot_shortcut_path(env, planner, path, sc_path, query, seed, args.output_dir)
        plot_comparison(env, planner, path, sc_path, query, seed, args.output_dir)

    print(f"\n{'='*55}")
    print(f"  All graphics saved to: {os.path.abspath(args.output_dir)}/")
    print(f"{'='*55}\n")


if __name__ == "__main__":
    main()
