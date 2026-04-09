# Eureka Problem - PRM Planner

> A Python package implementing **Probabilistic Roadmap (PRM)** path planning
> and **path shortcutting** post-processing for 2-D environments, based on the
> [OSR Robotics course](https://www.osrobotics.org/osr/planning/path_planning.html).

## Table of Contents

1. [Overview](#overview)
3. [Setup & Installation](#setup--installation)
5. [Algorithm: PRM](#algorithm-prm)
6. [Algorithm: Path Shortcutting](#algorithm-path-shortcutting)
7. [Test Script](#test-script)

## Overview

`prm_planner` provides three main components:

| Module | Contents |
|--------|----------|
| `environment_2d` | 2-D workspace with random triangular obstacles; collision checking; plotting helpers |
| `prm` | `PRM` class – roadmap construction and shortest-path query via Dijkstra |
| `shortcutting` | `shortcut_path()` – post-processing to reduce path length |

The package is a self-contained re-implementation of the exercises found at
[osrobotics.org/osr/planning](https://www.osrobotics.org/osr/planning/path_planning.html) but does not require any additional dependencies from here.

## Setup & Installation

### Conda

```bash
# 1. Clone the repository
git clone <repo-url>
cd prm_planner

# 2. Create and activate the conda environment
conda env create -f environment.yml
conda activate prm_planner

# 3. Verify the install
python -c "import prm_planner; print(prm_planner.__version__)"
```

---

## Algorithm: PRM

The **Probabilistic Roadmap** method is a two-phase sampling-based planner.

### Phase 1 – Build Roadmap

```
Algorithm: BUILD_PRM
Input:  Environment env, integer n_samples, float connection_radius
Output: Undirected graph G (roadmap)

G = empty graph

// Sampling
WHILE |G.nodes| < n_samples DO
    q = RANDOM_CONFIG(env.width, env.height)
    IF NOT env.check_collision(q) THEN
        G.ADD_NODE(q)

// Connection
FOR EACH node u IN G DO
    neighbours = { v IN G : dist(u,v) <= connection_radius AND v != u }
    FOR EACH v IN neighbours DO
        IF NOT G.has_edge(u, v) AND
           env.check_segment(u, v) THEN
            G.ADD_EDGE(u, v, weight=dist(u,v))

RETURN G
```

### Phase 2 – Query

```
Algorithm: QUERY_PRM
Input:  Graph G, start q_s, goal q_g
Output: Collision-free waypoint path, or None

// Connect start to roadmap
FOR EACH u IN nearest_nodes(G, q_s) DO
    IF env.check_segment(q_s, u) THEN
        G.ADD_EDGE(q_s, u)

// Connect goal to roadmap
FOR EACH v IN nearest_nodes(G, q_g) DO
    IF env.check_segment(q_g, v) THEN
        G.ADD_EDGE(q_g, v)

// Shortest path via Dijkstra
IF path_exists(G, q_s, q_g) THEN
    path = DIJKSTRA(G, q_s, q_g)
    RETURN path
ELSE
    RETURN None
```

## Algorithm: Path Shortcutting

Path shortcutting is a **post-processing** step applied to the path returned by
PRM. It iteratively replaces sub-paths with
shorter straight-line segments whenever those segments are collision-free.

```
Algorithm: PATH_SHORTCUTTING
Input:  Environment env,
        collision-free waypoint path  q = [q_0, q_1, …, q_n],
        integer max_iter
Effect: Reduce the Euclidean arc-length of q

FOR rep = 1 TO max_iter DO

    i = random integer in [0, |q-2]
    j = random integer in [i+1, |q|1]

    IF j - i < 2 THEN
        CONTINUE

    IF env.check_segment(q[i], q[j]) THEN
        // straight segment is collision-free so shortcut accepted
        q = q[0..i] + q[j..|q-1]        
        // remove intermediate waypoints

RETURN q
```

---

## Test Script

`tests/test_planning.py` generates a random map, runs PRM, applies
shortcutting, and saves **five graphics** to `--output-dir`.

### Usage

```bash
# Image reproducible run with seed 51268
python tests/test_planning.py --seed 51268
```

### Arguments

| Flag | Type | Default | Description |
|------|------|---------|-------------|
| `--seed` | int | *(random)* | RNG seed; omit for non-deterministic run |
| `--n-samples` | int | 150 | PRM sample count |
| `--radius` | float | 1.5 | PRM edge connection radius |
| `--n-obstacles` | int | 5 | Number of triangular obstacles |
| `--width` | float | 10.0 | Workspace width |
| `--height` | float | 10.0 | Workspace height |
| `--max-shortcut` | int | 300 | Shortcutting iterations |
| `--output-dir` | str | `outputs/` | Directory for saved images |

### Generated Graphics

**01 – Random map**

![Random map](images/01_map.png)

**02 – PRM roadmap**

![PRM roadmap](images/02_roadmap.png)

**03 – PRM path**

![PRM path](images/03_prm_path.png)

**04 – Shortcut path overlay**

![Shortcut path overlay](images/04_shortcut_path.png)

**05 – Before / after comparison**

![Before/after comparison](images/05_comparison.png)
