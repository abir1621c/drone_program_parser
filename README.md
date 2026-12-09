# Drone Program Parser

A lightweight, single-pass Python flight-script simulator and parser that computes a drone's **final 3D coordinates**, **total scalar distance traveled**, and **3D no-fly zone collisions** from compact, nested movement instructions.

---

## Key Features

- **Single-Pass $O(n)$ Stack Evaluation:** Uses a custom LIFO stack (`CustomStack`) to resolve arbitrary levels of nested repetition blocks without expanding command strings or hitting Python's recursion limit.
- **Constant-Time Multiplier Scaling:** Handles massive repetition counts (e.g., `10000000(F5 R2)`) in $O(n)$ time and $O(d)$ auxiliary space, where $n$ is script length and $d$ is maximum bracket nesting depth.
- **Vector Displacement vs. Scalar Path Distance:** Tracks both net 3D coordinates `(x, y, z)` and cumulative flight distance (representing total energy/battery path cost).
- **3D Obstacle / No-Fly Zone Detection:** Uses hierarchical 3D axis-aligned bounding-box (AABB) sweeping to fast-forward collision-free loops in $O(1)$ time while pinpointing exact collision coordinates when a path enters a restricted zone.
- **Zero External Dependencies:** Built purely with Python 3.8+ standard library modules.

---

## Command Syntax

| Command | Axis | Direction | Example |
| :--- | :--- | :--- | :--- |
| `F<n>` | `+Y` | Forward by `n` units (`n=1` if omitted) | `F10`, `F` |
| `B<n>` | `-Y` | Backward by `n` units | `B5` |
| `R<n>` | `+X` | Right by `n` units | `R4` |
| `L<n>` | `-X` | Left by `n` units | `L2` |
| `U<n>` | `+Z` | Up by `n` units | `U15` |
| `D<n>` | `-Z` | Down by `n` units | `D10` |
| `k(...)` | All | Repeat inner command block `k` times | `3(R2 L2)` |
| `# ...` | — | Line comment (ignored by parser) | `# Patrol sweep` |

---

## How the Algorithm Works

1. **Block State Accumulation:** Each stack frame stores the net displacement `(dx, dy, dz)`, total scalar `distance`, and single-iteration 3D bounding box `(min_x, max_x, min_y, max_y, min_z, max_z)` for the current nesting level.
2. **Entering a Loop (`k(`):** The parser pushes a new frame with multiplier `k` onto `CustomStack` and resets local block accumulators to zero.
3. **Exiting a Loop (`)`):** The parser pops the completed inner frame, scales its net displacement and scalar distance by `k` in $O(1)$ time, projects its bounding box across all `k` repetitions, and merges it into the parent frame.
4. **Obstacle Sweeping:** Before stepping through a repeated block `k(...)`, the parser checks whether the swept 3D bounding box across all `k` iterations overlaps any `Obstacle3D`. Non-overlapping loops are skipped in $O(1)$ time; overlapping loops jump directly to the intersecting iteration range.

---

## Project Structure

```text
drone-program-parser/
├── drone_parser/
│   ├── __init__.py       # Public package exports
│   ├── exceptions.py     # Custom syntax and stack exceptions
│   ├── stack.py          # Custom LIFO stack with depth tracking
│   ├── obstacles.py      # 3D AABB obstacle models & swept collision detection
│   └── parser.py         # Single-pass O(n) tokenizer and simulation engine
├── examples/
│   ├── sample_flight.txt # Sample multi-sweep 3D drone script
│   └── obstacles.json    # Sample 3D no-fly zone definitions
├── tests/
│   └── test_parser.py    # Unit tests covering parsing, edge cases, and obstacles
├── main.py               # CLI entry point (inline, file, demo, and interactive modes)
├── requirements.txt      # Dependency specification (standard library only)
└── README.md
```

---

## Quick Start

### 1. Run the Built-in Demo
```bash
python main.py --demo
```

### 2. Run an Inline Flight Script
```bash
python main.py --script "U10 2(F5 3(R2 L2) B5)"
```
**Output:**
```text
------------------------------------------------------------
Input Script       : U10 2(F5 3(R2 L2) B5)
Start Position     : (0, 0, 0)
Final 3D Position  : (0, 0, 10)
Total Distance     : 54 units
Max Stack Depth    : 3
Execution Time     : 0.032 ms
Obstacle Status    : CLEAR (No collisions)
------------------------------------------------------------
```

### 3. Run from a Script File with Obstacle Checking
```bash
python main.py --file examples/sample_flight.txt --obstacles examples/obstacles.json
```

### 4. Interactive Mode
```bash
python main.py
```

---

## Running Tests

```bash
python -m unittest discover -s tests -v
```
