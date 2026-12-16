<p align="center">
  <img src="docs/banner.png" alt="Pathfinder" width="100%">
</p>

**Pathfinder** plans the motion of **three boards** that move in the same focal plane, taking their instruments from
one asterism of three stars to the next **without ever touching each other**. For every move it returns a
trajectory in time: where each board is, how fast it moves, and when it starts.

<p align="center">
  <img src="docs/delayed_starts.gif" alt="Delayed starts" width="480"><br>
  <em>Hard mode, move 230 → 231: boards 0 and 1 wait 15 s (grey in the timeline) for board 2 to clear the way.</em>
</p>

---

## Contents

1. [The problem](#the-problem)
2. [The motion rule](#the-motion-rule)
3. [How the search works](#how-the-search-works)
4. [What it returns](#what-it-returns)
5. [The code](#the-code)
6. [Build and run](#build-and-run)
7. [Tests and results](#tests-and-results)
8. [Parameters](#parameters)

---

## The problem

- Every board has a **profile** (the CAD polygon, `CAD_coordinates.h`) and a **range**: the quadrilateral where it
  can bring its star. The range and the motion axes of each board are rotated by 120° with respect to the others.
- For every move the three start stars and the three destination stars are known, but not which board goes to
  which star: the first job is to **assign** them (`Board_set::list_alignments`).
- Two profiles must stay **at least 20 mm** apart (a 10 mm buffer per profile). This is the true distance between
  the polygons, so it holds at the corners too.
- If the stars themselves put two boards closer than 20 mm, the threshold of that pair drops to the distance
  available: otherwise that move could neither start nor end.
- Optionally the boards must not cover the field of view (`FOV_OPTIONS` in `helper.h`).
- Planning one move must take less than **0.3 s**.

## The motion rule

Every board follows its own polyline with a **constant speed modulus, 4 mm/s, the same for all**:

- it accelerates once at the start (trapezoidal ramp, 2 mm/s²), cruises at 4 mm/s along the whole path and
  decelerates once at the arrival;
- corners are rounded with **clothoid - arc - clothoid** curves: the direction turns continuously and the modulus
  stays 4 mm/s (centripetal acceleration ≤ 2 mm/s², jerk ≤ 2 mm/s³);
- the only freedom is a **delayed start**. No stops on the way, no slower boards;
- every board arrives **exactly** on its star.

If a move cannot be done this way it is **unsolved** and is not executed.

<p align="center">
  <img src="docs/direct_motion.gif" alt="Direct motion" width="480"><br>
  <em>Direct motion (Cedric extended, move 689 → 690): one straight line per board, no delay. Below: the timeline
  and the speed modulus, one ramp, the 4 mm/s cruise, one ramp.</em>
</p>

## How the search works

A move is planned by `Motion_planner::plan`. The idea in one line:
**synchronised A\* → smoothing → check in time and delays → another geometry, or unsolved move.**

```
 assignment ──► direct motion ──safe without delays?──► done
      │               │ no
      │               ▼
      │        A* without pauses (lattice, Independence Detection)
      │               ▼
      │        smoothing (shortcuts checked in time)
      │               ▼
      │        start delays (find_delays) ──► the fastest safe candidate wins
      │               │ none is safe
      │               ▼
      │        backup 1: space-time, one board at a time
      │        backup 2: geometry of the A* with pauses
      │               │ nothing
      └──────── next assignment ──► ... ──► unsolved move
```

### 1. Assignment

`Board_set::list_alignments` tries the 6 board → star permutations and keeps the valid ones: stars in range, real
profiles not touching at the arrival, field of view clear if required. It sorts them by **longest travel** (the one
that sets the duration of the move), then by the sum of the travels. The best one is tried first; if the move
fails, the others follow.

### 2. Direct motion

One straight line per board, from the start to the star. If it is safe **without delays** the move is done: no
search can do better. If it is safe with some delays it stays among the candidates. On the Cedric dataset 328 of
333 moves are solved here, in less than 0.1 ms.

### 3. A\* without pauses (`A_star`)

- **One lattice per board.** Every board has its own 30 mm square lattice, aligned with its two motion axes, with
  the origin at its start: the start is always an exact node.
- **State.** A state holds, for every board, its cell, its **phase** (waiting, moving, arrived) and its last
  direction.
- **Actions.** A board may wait only at the start (that is its delay). Once it has left it takes one step at every
  step of the search, never stops and never reverses. Its last step goes straight to the **exact star** (at most
  one cell, a turn of at most 90°).
- **Time.** Every step lasts the same (30 mm at 4 mm/s = 7.5 s), so the lattice path already is the constant speed
  motion with delayed starts (delay = steps waited × 7.5 s).
- **Edge checks.** Not only the nodes are checked: every step is sampled at the positions the boards have **at the
  same instant**, at most every 15 mm. With a 20 mm threshold the true distance between two samples stays
  ≥ 5 mm. Distances already computed are kept in a **cache**.
- **Independence Detection.** The search starts from three groups {0} {1} {2}, each searched alone. The plans are
  merged and the pairs from different groups are checked; two groups that collide are merged and planned again
  together, until there are no conflicts. The joint search of the three boards, which is expensive, is only used
  when they really get in each other's way.
- **Time guard.** The A\* has at most 170 ms, split into attempts with a growing heuristic weight
  (1.5 → 3 → 8 → 20, the last one with the three boards together), plus a limit on the expansions.

### 4. Smoothing

The staircase path of the lattice is shortened with straight shortcuts: from every waypoint *i* to the farthest
possible *j*. A shortcut shortens every board by a different amount and breaks the synchrony of the lattice, so it
is kept only if the **real motion in time** (`Trajectory::is_valid`) stays safe and is not slower.

### 5. Check in time and delays (`Trajectory`)

- `is_valid` checks every pair at samples in time. The next sample comes when a board has travelled at most 15 mm,
  or later if the two boards are so far apart that (relative speed ≤ 8 mm/s) they cannot get below the threshold
  before. Between two samples 5 mm are guaranteed.
- `find_delays` searches the start delays: first those suggested by the A\*, then no delay, then every combination
  on a 0.5 s grid up to 40 s, the fastest first. The safety of a pair depends only on the **difference** of the two
  delays, so every difference is checked once.

Among the direct motion, the A\* path and the smoothed path, the **fastest** safe candidate wins.

### 6. Backup strategies

Only if no candidate is safe, in the time left for the move:

- **backup 1, space-time** (`A_star::Mode::prioritized`): the boards are planned one after the other (all orders
  are tried), each one with the motion rule and with the boards already planned as **moving obstacles**. It finds
  the solutions where a board waits for another one to pass;
- **backup 2, geometry with pauses** (`A_star::Mode::pauses`): the old A\*, where a board may stop at a node. Only
  its geometry is used, executed anyway without pauses and checked in time.

They are rarely needed (9 moves out of 30,719 in the benchmarks), but without them those moves would be unsolved.

## What it returns

`Motion_planner::plan(start, destination)` returns a `Trajectory` object:

| What | Type | Meaning |
|---|---|---|
| `get_waypoints()` | `std::vector<Asterism>` | the waypoints: (x, y) positions in mm of the three boards, from the start to the exact destination |
| `get_delays()` | `std::array<double, 3>` | start delay of every board, in s |
| `get_track(b)` | `std::vector<Point>` | the polyline really travelled by board `b`, with the corner curves sampled every 0.1 mm |
| `position(t)` | `Asterism` | where the three boards are at time `t` (s) |
| `speed(t)` | `std::array<double, 3>` | speed modulus of every board at time `t`, in mm/s |
| `duration()`, `arrival(b)` | `double` | arrival of the last board, arrival of board `b` |
| `verified` | `bool` | `true` if the motion was checked safe; `false` = unsolved move, not to be executed |
| `note` | `std::string` | the geometry chosen: `"direct"`, `"A*"`, `"A* + smoothing"`, ... |

The motion in time is not a stored table: sample `position(t)` and `speed(t)` at the step you need.

## The code

| File | What it does |
|---|---|
| `helper.h` | own geometry (`Point`, `Polygon`, distances between polygons) and all the constants |
| `CAD_coordinates.h` | the vertices of the profiles, ranges and fields of view from the CAD |
| `Board` | one board: profile, range, motion axes, distances |
| `Board_set` | the three boards: collisions, field of view, assignments (`list_alignments`), thresholds of the move (`safety`) |
| `Asterism` | three stars (or three board positions) |
| `Discrete_point`, `State` | node of the lattice of one board; state of the A\* (cells, phases, directions) |
| `A_star` | A\* without pauses with Independence Detection, and the two modes of the backups |
| `Trajectory` | the motion in time: ramps, clothoids, check (`is_valid`) and delays (`find_delays`) |
| `Motion_planner` | the pipeline of one move (`plan`, `plan_from`) |
| `Simulation` | replays the trajectory in 0.1 s steps on the real profiles: collisions, minimum distance, arrival, motion rule |
| `Animation` | the SFML window: instrument, boards, paths, timeline and speed graph |
| `main.cpp` | the `show` and `bench` modes |
| `tests.cpp` | the automatic tests (`Pathfinder_tests`) |
| `datasets.h`, `data/*.csv` | the datasets: Cedric, Cedric extended, hard mode |

## Build and run

You need a C++20 compiler, CMake ≥ 3.20 and **SFML** (2.5 or 2.6). No other libraries.

```bash
cmake -S . -B build && cmake --build build -j
./build/Pathfinder                                      # Cedric, move after move, in the animation
./build/Pathfinder show data/hard_mode_r200.csv 1443    # the moves of a CSV dataset, from 1443 on
./build/Pathfinder bench data/hard_mode_r200.csv        # every move, no graphics: solved, durations, times
./build/Pathfinder bench data/hard_mode_r200.csv --sequence          # every move starts where the previous one arrived
./build/Pathfinder bench data/cedric_extended.csv --random 1000 --seed 1 --csv out.csv
./build/Pathfinder_tests                                # the automatic tests (about 45 s)
```

In the animation: **Space** pause, **↑ ↓** playback speed, **R** restart, **→** (or closing the window) next move.
The window fits the screen and can be resized.

The CSV files in `data/` hold one asterism per line, `x0,x1,x2,y0,y1,y2` in mm; lines starting with `#` are comments.

## Tests and results

`Pathfinder_tests` runs **23,589 checks in 8 groups**: geometry, instrument, motion and clothoids, check in time
and delays, assignments, A\*, every strategy alone, full planner. For every trajectory it checks: no collision,
motion rule respected, exact arrival, minimum distance never below the guaranteed one.

Benchmarks with `Pathfinder bench`:

| Dataset | Moves | Solved | Mean duration | Planning: median / max |
|---|---|---|---|---|
| Cedric | 333 | 333 | 64.4 s | 0.06 / 6 ms |
| Cedric extended | 3,695 | 3,695 | 55.8 s | 0.06 / 21 ms |
| Extended, 10,000 random pairs | 10,000 | 10,000 | 72.4 s | 0.07 / 76 ms |
| Hard mode r 200 mm | 1,999 | 1,999 | 50.4 s | 0.09 / 308 ms |
| Hard mode r 200 mm, seed 2 | 1,999 | 1,998 | 50.4 s | 0.09 / 137 ms |
| Hard mode r 230 mm, seed 3 | 1,999 | 1,999 | 57.7 s | 0.09 / 262 ms |

On all the 30,718 solved trajectories of the benchmarks the independent simulator finds **0 collisions**, the motion
rule always respected and the arrival always exact. The only unsolved move (678 → 679 of hard mode seed 2) is not
executed.

## Parameters

All in `helper.h`:

| Constant | Value | Meaning |
|---|---|---|
| `BOARD_PROFILE_BUFFER_WIDTH` | 10 mm | buffer per profile: two profiles stay at least 20 mm apart |
| `MIN_CLEARANCE` | 5 mm | true distance guaranteed along the whole motion |
| `BOARDS_CRUISE_VELOCITY` | 4 mm/s | cruise speed |
| `BOARDS_ACCELERATION`, `BOARDS_JERK` | 2 mm/s², 2 mm/s³ | ramps and corner curves (values to be confirmed with the motors) |
| `SEARCH_GRID_SIZE` | 30 mm | lattice step (7.5 s at 4 mm/s) |
| `HEURISTIC_WEIGHT` | 1.5 | heuristic weight of the first A\* attempt |
| `MOVE_TIME_LIMIT`, `SEARCH_TIME_LIMIT` | 300 ms, 170 ms | time for the whole move, and for the A\* |
| `DELAY_STEP`, `DELAY_MAX` | 0.5 s, 40 s | grid of the start delays |
| `FOV_OPTIONS` | `none` | whether the boards must leave the small or large field of view clear |
