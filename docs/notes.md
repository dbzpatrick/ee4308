# EE4308 — Autonomous Robot Systems: Comprehensive Study Notes

---

## Table of Contents

1. [Motion Models](#1-motion-models)
2. [Occupancy Grids & Mapping](#2-occupancy-grids--mapping)
3. [Path Planning](#3-path-planning)
4. [Local Planners & Trajectory Control](#4-local-planners--trajectory-control)
5. [UAV Systems](#5-uav-systems)
6. [GPS/INS Navigation & Kalman Filter](#6-gpsins-navigation--kalman-filter)
7. [UAV Flight Dynamics & Control](#7-uav-flight-dynamics--control)

---

## 1. Motion Models

### Why Motion Models?

A robot needs to estimate where it is in the world. Since real-world motion is noisy and imperfect, we use mathematical models to predict the robot's new position after each movement command.

Every robot path can be approximated as a series of small circular arcs. The smaller these intervals, the more accurate the estimate — but computers can only work with finite-sized steps.

---

### 1.1 Key Notation

| Symbol | Meaning |
|--------|---------|
| `t` | Current time step (discrete) |
| `Δt` | Duration of one time step |
| `v_t` | Forward linear velocity at step t (positive = forward) |
| `ω_t` | Angular velocity at step t (positive = turning left) |
| `r_t` | Turn radius = v_t / ω_t |
| `P_t = [x_t, y_t, φ_t]` | Robot pose: position + heading angle |
| `φ` | Heading angle in world frame |

---

### 1.2 Velocity Motion Model

The most basic model. You command the robot with `(v, ω)` and use geometry to compute the new pose.

**For a curved turn (ω ≠ 0):**

First find the centre of the turning circle:
```
x_c = x_{t-1} - (v_t/ω_t) * sin(φ_{t-1})
y_c = y_{t-1} + (v_t/ω_t) * cos(φ_{t-1})
```

Then the new pose after rotating by `Δφ = ω_t * Δt`:
```
x_t = x_{t-1} - (v_t/ω_t)*sin(φ_{t-1}) + (v_t/ω_t)*sin(φ_{t-1} + ω_t*Δt)
y_t = y_{t-1} + (v_t/ω_t)*cos(φ_{t-1}) - (v_t/ω_t)*cos(φ_{t-1} + ω_t*Δt)
φ_t = φ_{t-1} + ω_t*Δt
```

**For straight motion (ω = 0):**
```
x_t = x_{t-1} + v_t*Δt*cos(φ_{t-1})
y_t = y_{t-1} + v_t*Δt*sin(φ_{t-1})
φ_t = φ_{t-1}
```

**Problems with this model:**
- Assumes velocities are applied instantaneously (real robots can't do this)
- Uses finite time steps → approximation error
- Very noisy — better models use sensor information

**Simpler variant:** Treat all moves as straight + rotate at end:
```
x_t = x_{t-1} + v_t*Δt*cos(φ_{t-1})
y_t = y_{t-1} + v_t*Δt*sin(φ_{t-1})
φ_t = φ_{t-1} + ω_t*Δt
```
Less accurate, but simpler.

---

### 1.3 Odometry Motion Model (Wheel Encoders)

More accurate because it uses real sensor readings. Wheel encoders measure how much each wheel has actually rotated, rather than assuming the commanded velocity was followed exactly.

**Setup:** Two-wheel differential drive robot. Parameters:
- `L` = axle track (distance between wheel centres)
- `W` = wheel diameter
- `ϑ_t,L`, `ϑ_t,R` = cumulative wheel rotation (left, right) at time t
- `Δϑ_L = ϑ_t,L - ϑ_{t-1,L}` = wheel rotation increment

**Deriving robot velocities from encoders:**

Angular velocities of wheels:
```
ϑ̇_L ≈ Δϑ_L / Δt
ϑ̇_R ≈ Δϑ_R / Δt
```

Linear velocities of wheels:
```
v_L = (W/2) * ϑ̇_L
v_R = (W/2) * ϑ̇_R
```

Robot linear velocity:
```
v_t = (v_R + v_L) / 2 = (W/4)(ϑ̇_R + ϑ̇_L) ≈ W(Δϑ_L + Δϑ_R) / (4Δt)
```

Robot angular velocity:
```
ω_t = (v_R - v_L) / L = (W/2L)(ϑ̇_R - ϑ̇_L) ≈ W(Δϑ_R - Δϑ_L) / (2LΔt)
```

Turn radius:
```
r_t = L(Δϑ_R + Δϑ_L) / (2(Δϑ_R - Δϑ_L))
```

**Key insight on orientation change:**
```
Δφ = (W/2L)(Δϑ_R - Δϑ_L)
```
The change in heading is **proportional to the difference in wheel rotations, regardless of the path taken**. This greatly simplifies trajectory generation.

**Final odometry model** (same equations as velocity model, but `v_t`, `ω_t`, `r_t` are now computed from encoder readings):
```
x_t = x_{t-1} - r_t*sin(φ_{t-1}) + r_t*sin(φ_{t-1} + Δφ)    if ω_t ≠ 0
y_t = y_{t-1} + r_t*cos(φ_{t-1}) - r_t*cos(φ_{t-1} + Δφ)
φ_t = φ_{t-1} + Δφ
```

---

### 1.4 IMU Improvement

Modern robots have an Inertial Measurement Unit (IMU) which measures:
- 3-DOF linear accelerations
- 3-DOF angular velocities

With IMU:
- `v_t = a_{t,x} * Δt` (from forward acceleration)
- `ω_t = ω_{t,z}` (angular velocity about z-axis)

This avoids relying on unrealistic step-input velocity commands.

---

### 1.5 Multi-Sensor Fusion

Sensors are always noisy. In practice, control input + wheel encoders + IMU are combined:

```
Control input (u_t) + Wheel encoders (ϑ) + IMU → Fusion → Motion Estimation
```

This is typically done with probabilistic (Bayesian) methods for best accuracy.

---

## 2. Occupancy Grids & Mapping

### What is an Occupancy Grid?

An occupancy grid is a discrete 2D map where each cell stores information about whether that region is **free**, **occupied**, or **unknown**. Most common mapping technique for mobile robots.

**Trade-offs in cell size:**
- Too coarse → closes off narrow corridors the robot could fit through
- Too fine → too much memory and processing needed
- Use a dynamic data structure (dictionary/tree) that grows with explored regions

---

### 2.1 Cell Types

| Type | Meaning |
|------|---------|
| Free | Robot can travel here — no obstacles |
| Occupied | Obstacle present — robot cannot pass |
| Unknown | Not yet observed |

---

### 2.2 Inflation Zones

Robots have a physical size (footprint). A robot following a path that passes right next to an obstacle will collide. **Inflation** adds a buffer zone around obstacles equal to (or slightly larger than) the robot's radius.

**Important subtlety:**
- Inflation zones should be tracked separately from obstacle zones
- If inflation = obstacle, a sensor reading could flip an inflated cell to "free", causing the robot to get too close to a real wall
- A safer approach: maintain separate inflation counters, and only remove inflation when the underlying obstacle is confirmed free

---

### 2.3 Coordinate Conversion

Real-world coordinates `(x, y)` are floating point. Grid indices `(i, j)` are integers.

Given cell size `δ` and map centre at world `(x_0, y_0)`:
```
i = round((x - x_0) / δ)
j = round((y - y_0) / δ)
```

---

### 2.4 Inverse Sensor Model

Given robot pose `(x', y', φ')` and a sensor measurement `(r_k, θ_k)` (range and bearing in robot frame), find the obstacle position in world frame:
```
W_x_k = x' + r_k * cos(φ' + θ_k)
W_y_k = y' + r_k * sin(φ' + θ_k)
```

Then convert to grid index:
```
i = round((W_x_k - x_0) / δ)
j = round((W_y_k - y_0) / δ)
```

Mark cell `(i, j)` as OCCUPIED. All cells along the beam from the robot to the obstacle are FREE.

---

### 2.5 Line Algorithms (Filling Free Zones)

To mark cells along a sensor beam as free, you need an algorithm to find all cells a line passes through.

#### Bresenham Line Algorithm

Walk along the **longer** axis, one cell at a time. For each step, use accumulated error to decide when to also step on the shorter axis.

Gives exactly one cell per column. Fast, integer arithmetic only. May skip corner cells when the line passes through a grid corner diagonally.

```
dx = |x1 - x0|, dy = |y1 - y0|
sx = sign(x1-x0), sy = sign(y1-y0)
error = dx - dy

loop:
    mark_cell(x, y)
    if (x,y) == (x1,y1): stop
    e2 = 2 * error
    if e2 > -dy:  error -= dy;  x += sx
    if e2 <  dx:  error += dx;  y += sy
```

#### Adding Diagonally

Same as Bresenham, but when both axes need to move simultaneously (diagonal step), first mark the horizontal neighbour cell before moving. Catches one extra cell per diagonal step.

```
    if move_x AND move_y:
        mark_cell(x + sx, y)   ← extra cell added here
    # then proceed as Bresenham
```

#### Collision Detection Algorithm

Tracks **every grid boundary the line crosses**. Each time the ray crosses a vertical grid line, it enters a new column. Each time it crosses a horizontal grid line, it enters a new row.

```
nx = |dx|, ny = |dy|    (total boundary crossings)
px = 0, py = 0          (crossings done so far)
mark_cell(x0, y0)

while px < nx or py < ny:
    tx = (0.5 + px) / nx    # fraction of journey to next vertical boundary
    ty = (0.5 + py) / ny    # fraction of journey to next horizontal boundary

    if tx < ty:             # vertical boundary first
        x += sx; px++
        mark_cell(x, y)
    elif ty < tx:           # horizontal boundary first
        y += sy; py++
        mark_cell(x, y)
    else:                   # exact corner hit
        mark_cell(x+sx, y)  # horizontal neighbour
        mark_cell(x, y+sy)  # vertical neighbour
        x += sx; y += sy; px++; py++
        mark_cell(x, y)     # diagonal destination
```

**Why it matters for occupancy grids:** In robot mapping, every cell the beam passes through is *free*. Skipping even one cell leaves it marked "unknown" instead of "free", corrupting the map. Collision detection is the most correct approach.

---

### 2.6 Occupancy Conflicts

When adjacent sensor beams overlap, or when the robot moves and re-scans an area:
- A longer beam may mark a cell as free that a shorter beam marked as occupied
- For non-probabilistic maps: keep the occupied state (safer)
- Better: use probabilistic updates (see below)

---

### 2.7 Probabilistic Mapping: Bayes Theorem

**Bayes Theorem:**
```
P(cell | z) = P(z | cell) * P(cell) / P(z)
```
- Posterior = Likelihood × Prior / Evidence
- We want to know: given all sensor readings, how probable is it that a cell is occupied?

**Assumptions used to make this tractable:**
1. **Known path** — robot's trajectory is known
2. **Independent cells** — each cell's occupancy is independent (factorises the joint probability from O(2^n) to O(n))
3. **Static world** — environment doesn't change
4. **Markovian** — current measurement depends only on current state, not history

---

### 2.8 Hits and Misses (Simple Counting)

```
Bel_t(i,j) = Hits_t(i,j) / (Hits_t(i,j) + Misses_t(i,j))
```

- **Hit**: sensor beam ended at this cell (obstacle detected here)
- **Miss**: sensor beam passed through this cell without ending here (cell is free)

If `Bel > 0.5` → occupied. If `Bel = 0.5` → use previous belief.

---

### 2.9 Log-Odds Binary Bayes Filter

The recommended approach. Uses **log-odds** instead of probabilities to avoid numerical instability near 0 and 1.

**Why log-odds?**
- Probabilities near 0 or 1 suffer floating-point truncation after many updates
- Log makes updates additive (just add/subtract a constant each update — very fast)
- Symmetric: `log(0.8/0.2) = -log(0.2/0.8)` — adding the same magnitude for occupied and free

**Log-odds definition:**
```
l = log(p / (1-p))
```
Convert back to probability:
```
p = 1 - 1/(1 + exp(l))
```

**Update rule:**
```
l_t(i,j) = l_{t-1}(i,j) + l_inv - l_0
```
Where:
- `l_inv` = log-odds from current measurement (l_occ or l_free or 0)
- `l_0` = prior log-odds (0 means 50/50 prior)

**Values:**
| Variable | Meaning | Typical value |
|----------|---------|---------------|
| `l_0` | Prior (unknown cells) | 0 (50% occupied) |
| `l_occ` | Log-odds for one "occupied" reading | log(0.8/0.2) ≈ +1.39 |
| `l_free` | Log-odds for one "free" reading | log(0.2/0.8) ≈ -1.39 |
| `L_occ` | Threshold to declare occupied | log(0.99/0.01) ≈ +4.6 |
| `L_free` | Threshold to declare free | log(0.01/0.99) ≈ -4.6 |

**Algorithm per timestep:**
```
For each sensor beam:
    If obstacle found at (i_o, j_o):
        l(i_o, j_o) += l_occ - l_0         ← occupied cell
        for each cell (i,j) before obstacle:
            l(i, j) += l_free - l_0         ← free cells along beam

    If no obstacle (max range reading):
        for each cell (i,j) in beam:
            l(i, j) += l_free - l_0         ← all free along beam

    Cells not in any beam:
        unchanged
```

---

### 2.10 Planner vs. Grid Interpretation

The planner treats cells differently from the raw grid:

| Grid state | Planner sees |
|-----------|-------------|
| Confirmed free (l ≤ L_free) | Free — go |
| Unknown (L_free < l < L_occ) | Free (optimistic exploration) |
| Confirmed occupied (l ≥ L_occ) | Stop — obstacle |
| Inflated | Stop — safety buffer |

---

## 3. Path Planning

### Overview

Path planning finds a route from the robot's current position to a goal, given an occupancy grid.

**Key terminology:**

| Term | Meaning |
|------|---------|
| Complete | If a path exists, it will be found |
| Optimal | Finds the shortest path |
| Terminable | Always terminates (even if no path) |
| Admissible heuristic | Never overestimates the true cost |
| Online | Plans while robot is moving |
| Offline | Plans before robot starts moving |

**Directions:**
- **Cardinal**: N, S, E, W (4-connected grid)
- **Ordinal**: NW, NE, SW, SE (diagonals)
- **8-connected / Octile**: All 8 directions

**Diagonal blocking:** A robot cannot move diagonally through a corner touching two occupied cells — this would require zero footprint. The planner must check for this.

---

### 3.1 Distance Metrics

| Name | Formula | Best for |
|------|---------|----------|
| Manhattan (L1) | Σ\|p_d - q_d\| | 4-connected grids |
| Chebyshev (L∞) | max\|p_d - q_d\| | 8-connected grids |
| Octile | S√2 + (L-S), where L=max diff, S=min diff | 8-connected grids |
| Euclidean (L2) | √(Σ(p_d - q_d)²) | Any-angle planners |

**Octile** is the most accurate for grid movement as it matches natural movement.

---

### 3.2 G-cost, H-cost, F-cost

| Cost | Meaning | Depends on obstacles? |
|------|---------|----------------------|
| **G-cost** | Distance from start to current node (actual path cost) | Yes |
| **H-cost** | Estimated distance from current node to goal (heuristic) | No |
| **F-cost** | G + H | Yes (because of G) |

**F-cost is the key to A\*:** The optimal path follows cells with minimum F-cost.

---

### 3.3 Depth First Search (DFS)

- Uses a **stack** (LIFO)
- Explores the most recently added node first
- Complete and terminable, but **rarely optimal**
- Usually produces a strange, winding path

```
list = stack
push(start)
while list not empty:
    current = pop()
    if current == goal: trace back and return path
    for each free neighbour:
        neighbour.parent = current
        push(neighbour)
```

---

### 3.4 Flood Fill / Breadth First Search (BFS)

- Uses a **queue** (FIFO)
- Explores the oldest added node first
- Complete, terminable, **optimal for uniform costs**
- But treats diagonal and cardinal moves the same → can be non-optimal on octile grids

```
list = queue
enqueue(start)
while list not empty:
    current = dequeue()
    if current == goal: trace back and return path
    for each free neighbour:
        neighbour.parent = current
        enqueue(neighbour)
```

---

### 3.5 Greedy Best First Search (GBFS)

- Like DFS but picks the node **closest to the goal** (uses H-cost only)
- Fast, but rarely optimal
- Can be fooled by misleading heuristics

---

### 3.6 Dijkstra's Algorithm

- Like BFS but picks the node **closest to the start** (uses G-cost only)
- Complete, terminable, **always optimal**
- Slow — explores a lot of the map
- Works for non-uniform cost grids
- Popular and very generalisable

```
initialise all g_costs = ∞
start.g_cost = 0
list = priority queue (sorted by g-cost)
while list not empty:
    current = remove cheapest
    if current == goal: trace back and return path
    for each free neighbour:
        tentative_g = g_cost(current) + step_cost
        if tentative_g < neighbour.g_cost:
            neighbour.g_cost = tentative_g
            neighbour.parent = current
            add to list
```

---

### 3.7 A* Algorithm

- Combines Dijkstra and GBFS: uses **F = G + H**
- Complete, terminable, **optimal** (when heuristic is admissible)
- Much faster than Dijkstra because the heuristic guides search toward the goal

**Tuning:** With `F = αG + βH`:
- `α > β` → Dijkstra-like (more thorough, slower)
- `β > α` → GBFS-like (faster, possibly non-optimal)

```
initialise all h_costs, g_costs = ∞, visited = false
start.g_cost = 0
list = priority queue (sorted by f-cost)
while list not empty:
    current = remove cheapest
    if current.visited: continue      ← skip already-optimal nodes
    current.visited = true
    if current == goal: trace back and return path
    for each free neighbour:
        tentative_g = calc_g(neighbour, current)
        if tentative_g < neighbour.g_cost:
            neighbour.g_cost = tentative_g
            neighbour.parent = current
            add to list
```

**A\* is the most popular algorithm** for robot path planning due to its speed, optimality, and simplicity.

---

### 3.8 Theta* (Any-Angle Path Planning)

A\* is constrained to octile directions → paths look unnatural and are not truly shortest. Theta\* allows paths in any direction by checking **line-of-sight (LOS)** between nodes.

**Key idea:** When expanding a node, instead of using the current node as the parent, try the **current node's parent** if there's a direct LOS to the neighbour. This effectively shortcuts corners.

**Variants:**
- Basic Theta*: standard LOS check at each expansion
- Angle Propagation Theta*: adds visibility cone information
- Lazy Theta*: delays LOS checks until necessary (faster, works in 3D too)

**Problems:** Near-optimal but slower than A\* + post-processing. Can hug obstacles closely.

---

### 3.9 Taut Paths

A path is **taut** if every heading change wraps tightly around an obstacle corner. Octile planners (A\*, Dijkstra) produce non-taut paths that must be post-processed.

Post-processing: keep only turning points that have LOS to each other. Not always optimal, but much better than the raw octile path.

---

### 3.10 Artificial Potential Fields (APF)

A physics-inspired approach: treat the goal as an attractive force and obstacles as repulsive forces. The robot follows the net force gradient.

**Forces:**
- **Attractive** (from goal): increases with distance to goal
  - Quadratic zone (near goal): `F_att = k_att * (q_goal - q)`
  - Conical zone (far from goal): `F_att = k_att * d*_goal * (q_goal - q) / d(q, q_goal)`
- **Repulsive** (from each obstacle): decreases with distance, zero beyond threshold `d*_i`
  - `F_rep = k_rep * (1/d - 1/d*) * (1/d³) * (q - q_i)`

**Total force:** `F = F_att + ΣF_rep,i`

**Strengths:**
- Smooth paths (obstacle influence creates natural curves)
- Easy to convert force to velocity/acceleration commands

**Weaknesses:**
- Can get stuck in **local minima** (where F_att and F_rep cancel but not at goal)
- Non-optimal paths

**Practical combination:** Use a global planner (A\*) for the overall route, then APF for local smooth navigation.

---

### 3.11 Other Path Planners (Overview)

| Planner | Key idea | Strength | Weakness |
|---------|---------|---------|---------|
| Visibility Graph | Connect obstacle corners with direct edges | Optimal any-angle | Needs full map |
| Subgoal Graphs | Pre-process grid to find key corner subgoals | Very fast after pre-processing | Needs static, known map |
| ANYA | Interval-based any-angle search | Always optimal | Slow |
| PRM (Probabilistic Roadmap) | Randomly sample nodes in free space, connect k-nearest | Any-angle, generalisable | Probabilistically complete only |
| RRT (Rapidly-Exploring Random Tree) | Grow tree by sampling random nodes | Generalisable (high DOF, kinodynamic) | Non-optimal |

---

## 4. Local Planners & Trajectory Control

### 4.1 Global vs. Local Planner

| | Global Planner | Local Planner (Controller) |
|-|---------------|--------------------------|
| Also called | Planner | Controller |
| Scope | Entire map | Local neighbourhood |
| Purpose | Find optimal path to goal | Move robot along that path |
| Handles dynamic obstacles? | No (usually) | Yes |

**Pipeline:** Global planner → Smoother → Local planner

---

### 4.2 Path Smoothers

Raw paths from A\*/Dijkstra are jagged. Smoothers make them kinematically feasible.

**Gradient Descent:**
```
Minimise: Σ [ω_s * |Δs_{i+1} - Δs_i|² + ω_d * |s_i - x_i|²]
```
Reduces "wiggliness" (first term) while staying close to original path (second term).

**Moving Average / Convolution:**
```
s_i = Σ_{j=-m}^{m}  x_{i+j} / (2m+1)    (simple)
s_i = Σ a_{i+j} * x_{i+j}               (weighted)
```

**Spline Fitting:** Fit a smooth curve through waypoints (see below).

---

### 4.3 Spline Continuity

| Continuity | Condition | Feel |
|-----------|-----------|------|
| C⁰ | Path is continuous (no gaps) | Very jerky — direction jumps |
| C¹ | Gradient also continuous | Jerky — acceleration jumps |
| C² | Curvature also continuous | Smooth — like a smooth lift ride |

---

### 4.4 Cubic Hermite Splines (C¹)

Fit a 3rd-order polynomial between two points with specified positions and velocities:

Parameters: `P_i, Ṗ_i, P_f, Ṗ_f, t_i, t_f`

Position polynomial:
```
x(t) = a_0 + a_1*t + a_2*t² + a_3*t³
```

Coefficients found by solving `A = M⁻¹ X` where `X = [x_i, ẋ_i, x_f, ẋ_f]ᵀ`

**Property:** Setting `t_i = 0`, the matrix M depends only on `Δt = t_f - t_i`. Point spacing is proportional to velocity.

**Trade-off:** Jerking occurs between consecutive spline segments (acceleration is discontinuous at join points).

---

### 4.5 Quintic Hermite Splines (C²)

5th-order polynomial — also specifies accelerations at endpoints:

Parameters: `P_i, Ṗ_i, P̈_i, P_f, Ṗ_f, P̈_f, t_i, t_f`

```
x(t) = a_0 + a_1*t + a_2*t² + a_3*t³ + a_4*t⁴ + a_5*t⁵
```

No jerking between segments. Costlier to compute than cubic.

---

### 4.6 Hermite Spline Parameters from Waypoints

- Start/end **positions** come from path waypoints (turning points)
- **Velocities**: magnitude is arbitrary but direction is interpolated (averaged) between path segments
- **Accelerations** (for quintic): set to 0 for simplicity, or interpolated

---

### 4.7 Pure Pursuit

A simple, effective local planner that follows a path by always targeting a **lookahead point** ahead of the robot.

**Steps:**
1. Find the closest point on the path to the robot
2. Move along the path from that point toward the goal
3. Find the **lookahead point** = first point at least distance `L` away
4. Follow a circular arc toward the lookahead point

**Computing the arc:**

Transform lookahead point `(x_p, y_p)` from world frame to robot frame:
```
x' = (x_p - x_t)*cos(φ_t) + (y_p - y_t)*sin(φ_t)
y' = (y_p - y_t)*cos(φ_t) - (x_p - x_t)*sin(φ_t)
```

Curvature of the arc:
```
κ = 2y' / L²    where L = lookahead distance
```

Control velocities:
- Choose a desired `v_t`
- Then `ω_t = κ * v_t`

---

### 4.8 Regulated Pure Pursuit (Improvements)

| Improvement | Rule |
|-------------|------|
| Vary lookahead with speed | `L_t = v_t * g_l` (longer lookahead at higher speed) |
| Curvature heuristic | Slow down when curvature exceeds threshold: `v' = v * κ_h/κ` |
| Proximity heuristic | Slow down near obstacles: `v' = v * d_O/d_prox` |

---

## 5. UAV Systems

### 5.1 What is a UAV?

An unmanned aerial vehicle (UAV) is an aircraft that can perform automated flight missions without a human pilot on board.

**Types:**
- Multirotor (quadrotor): most common for autonomy
- Coaxial helicopter: dual counter-rotating rotors
- Single-rotor helicopter: most efficient for long endurance
- Fixed-wing: best for speed and range
- Hybrid (VTOL): takeoff like a helicopter, fly like a fixed-wing

---

### 5.2 Core UAV System Architecture

```
Sensing → State Estimation → Planning → Control → Actuation
```

**Key subsystems:**
- **Positioning**: GPS, IMU, cameras, LiDAR, radar
- **SLAM**: Simultaneous Localisation and Mapping
- **Inner loop control**: Stabilises attitude (roll, pitch, yaw)
- **Outer loop control**: Controls position (x, y, z)
- **Mission management**: State machines, task scheduling

---

### 5.3 Safety Modes

| Mode | Trigger |
|------|---------|
| Auto return home | Sensor fault, lost signal >10s, soft geo-fence hit |
| Auto land | Low battery, board failure, tracking error >2m |
| Flight termination | Hard geo-fence breach, autopilot lock-up, attitude >45° |

---

## 6. GPS/INS Navigation & Kalman Filter

### 6.1 Coordinate Systems

**Geodetic:** (latitude φ, longitude λ, altitude h)

**ECEF (Earth-Centred Earth-Fixed):**
```
X_e = (N(φ) + h) * cos(φ) * cos(λ)
Y_e = (N(φ) + h) * cos(φ) * sin(λ)
Z_e = (b²/a²) * N(φ) + h) * sin(φ)
```

**Local NED (North-East-Down):**
```
[X_n, Y_n, Z_n]ᵀ = Rᵀ * ([X_e, Y_e, Z_e]ᵀ - [X_e0, Y_e0, Z_e0]ᵀ)
```

**Body to NED rotation** uses Euler angles (roll φ, pitch θ, yaw ψ).

---

### 6.2 GPS

GPS determines position from time-of-flight measurements to ≥4 satellites. Position is found by solving:

```
(x_i - x)² + (y_i - y)² + (z_i - z)² = (c*(t̃_i - s_i) - b)²
```

Requires at least 4 satellites for 3D position + clock bias. Other systems: GLONASS (Russia), BeiDou (China), Galileo (Europe).

---

### 6.3 IMU

An **Inertial Measurement Unit** measures:
- 3-DOF linear accelerations (accelerometer)
- 3-DOF angular velocities (gyroscope)

**Simplified accelerometer model:**
```
f_measured = f_true + b_a + w_a
```
Where `b_a` is constant bias and `w_a` is Gaussian white noise.

**Simplified gyroscope model:**
```
ω_measured = ω_true + b_ω + w_ω
```

---

### 6.4 Kalman Filter

The Kalman Filter is the optimal state estimator for linear systems with Gaussian noise. It recursively fuses predictions (from the motion model) with measurements (from sensors).

**System model:**
```
x(k+1) = F*x(k) + G*u(k) + v(k)     (process noise v ~ N(0,Q))
y(k)   = H*x(k) + w(k)              (measurement noise w ~ N(0,R))
```

**Three steps:**

**Step 1 — Predict:**
```
x̂(k+1|k) = F*x̂(k|k) + G*u(k)
P(k+1|k) = F*P(k|k)*Fᵀ + Q
```

**Step 2 — Compute Kalman Gain:**
```
S = H*P(k+1|k)*Hᵀ + R
W = P(k+1|k)*H*S⁻¹
```

**Step 3 — Update:**
```
x̂(k+1|k+1) = x̂(k+1|k) + W*(y(k+1) - H*x̂(k+1|k))
P(k+1|k+1) = P(k+1|k) - W*S*Wᵀ
```

**Why it works:** The Kalman gain `W` balances trust between prediction (via P) and measurement (via R). High measurement noise → trust prediction more. High process noise → trust measurement more.

---

### 6.5 Extended Kalman Filter (EKF)

For **nonlinear** systems, the EKF linearises around the current estimate using Jacobians.

**Nonlinear system:**
```
x(k+1) = f(x(k), u(k)) + v(k)
y(k)   = h(x(k)) + w(k)
```

**Predict step** (uses nonlinear functions directly):
```
x̂(k+1|k) = f(x̂(k|k), u(k))
F_k = ∂f/∂x evaluated at x̂(k|k)
P(k+1|k) = F_k*P(k|k)*F_kᵀ + Q
```

**Update step** (uses Jacobian of h):
```
H_k = ∂h/∂x evaluated at x̂(k+1|k)
S = H_k*P(k+1|k)*H_kᵀ + R
W = P(k+1|k)*H_kᵀ*S⁻¹
x̂(k+1|k+1) = x̂(k+1|k) + W*(y(k+1) - h(x̂(k+1|k)))
P(k+1|k+1) = P(k+1|k) - W*H_k*P(k+1|k)
```

---

### 6.6 EKF: Attitude and Heading Reference System (AHRS)

Estimates roll, pitch, yaw using gyroscope + accelerometer + magnetometer.

Uses **quaternions** to avoid gimbal lock (singularity that plagues Euler angles):
```
q = q_0 + q_1*i + q_2*j + q_3*k = cos(θ/2) + sin(θ/2)*v̂
```

**State vector:** `[q_0, q_1, q_2, q_3, b_p, b_q, b_r]ᵀ` (quaternion + gyro biases)

Update sources:
- **Accelerometer**: estimates gravity direction → roll and pitch
- **Magnetometer**: estimates North direction → yaw

---

### 6.7 EKF: Inertial Navigation System (INS)

Estimates position and velocity by integrating accelerometer readings:

**State:** `[x, y, z, v_x, v_y, v_z, b_x, b_y, b_z]ᵀ`

**Simplified process model (for short-range navigation):**
```
ẋ = v_x
ẏ = v_y
ż = v_z
v̇_x = f_x - b_x
v̇_y = f_y - b_y
v̇_z = f_z - b_z
ḃ_x = ḃ_y = ḃ_z = 0
```

**Measurement:** GPS provides position `(x, y, z)` to correct the INS drift.

**Key insight:** GPS alone is noisy and has latency. IMU alone drifts. Together (GPS/INS fusion via EKF), you get accurate, smooth, high-rate state estimates.

---

## 7. UAV Flight Dynamics & Control

### 7.1 Flight Dynamics Model

A mathematical description of how forces produce motion. Needed for:
- Designing automatic flight control laws
- Analysing structural stability

**Two approaches:**
1. **First-principles**: physics equations (complex, nonlinear, rigorous)
2. **System identification**: fit data from flight tests (simplified, linear, black-box)

---

### 7.2 Rigid Body Dynamics (Same for All Aircraft)

**Forces → linear acceleration:**
```
[u̇, v̇, ẇ] = (1/m)*[F_x, F_y, F_z] - [p,q,r] × [u,v,w]
```

**Torques → angular acceleration:**
```
[ṗ, q̇, ṙ] = J⁻¹ * ([M_x, M_y, M_z] - [p,q,r] × J*[p,q,r])
```

**Kinematics** (convert body-frame velocities to world-frame position and Euler angles):
```
[ẋ, ẏ, ż]ᵀ = R_nb * [u, v, w]ᵀ    (rotation matrix from body to NED)
[φ̇, θ̇, ψ̇]ᵀ = S⁻¹ * [p, q, r]ᵀ
```

---

### 7.3 Quadrotor Model

Four rotors — all thrust is in the body z-axis. Motion is controlled by adjusting motor speeds:

| Motion | How |
|--------|-----|
| Altitude (thrust) | Increase all 4 motors |
| Roll | Increase one side, decrease other |
| Pitch | Increase front/back, decrease other |
| Yaw | Increase CW pair, decrease CCW pair |

**Motor dynamics (1st order):**
```
τ*Ω̇ = -Ω + (m*δ + c)
```
(Motor speed responds to PWM command with time constant τ)

---

### 7.4 Flight Control Structure

Three layers:

1. **Inner Loop** — attitude control (fast, ~100 Hz)
   - Stabilises roll, pitch, yaw
   - Designed to ADS-33E-PRF military standards
2. **Outer Loop** — position control (slower, ~50 Hz)
   - Controls x, y, z position
   - Generates desired attitude commands for inner loop
3. **Mission Manager** — state machines, waypoints

**Control flow:**
```
Desired position → Outer loop → Desired attitude/thrust → Inner loop → Motor speeds
```

---

### 7.5 LQR (Linear Quadratic Regulator)

Optimal state feedback control. Minimises:
```
J = ∫₀^∞ (xᵀ*Q*x + uᵀ*R*u) dt
```

**Solution:** `u = -Kx` where `K = R⁻¹BᵀP` and P solves the Algebraic Riccati Equation (ARE):
```
PA + AᵀP + Q - PBR⁻¹BᵀP = 0
```

Q penalises state deviation. R penalises control effort. Tune these matrices to balance performance vs. energy use.

---

### 7.6 H∞ Control (Inner Loop)

Designed to minimise the **worst-case effect of disturbances** (wind gusts) on the output:

```
min_controller  ||T_{zw}||_∞
```

Where `||T||_∞` = maximum gain across all frequencies.

**Why H∞ for inner loop?** Wind disturbances enter here. Minimising their worst-case effect gives robust attitude stability across all flight conditions, without needing gain scheduling.

---

### 7.7 RPT Control (Outer Loop)

**Robust and Perfect Tracking** — designed so the output tracks the reference perfectly in the presence of any initial conditions and disturbances.

Key feature: exploits all available reference information (position, velocity, acceleration) — particularly useful for formation flight and complex manoeuvres.

---

## Quick Reference: Algorithm Comparison

### Path Planners

| Algorithm | Complete | Optimal | Speed | Cost used |
|-----------|---------|---------|-------|-----------|
| DFS | Yes | No | Fast | None |
| BFS / Flood Fill | Yes | Yes* | Medium | Steps |
| GBFS | Yes | No | Fast | H only |
| Dijkstra | Yes | Yes | Slow | G only |
| A* | Yes | Yes | Fast | F = G + H |
| Theta* | Yes | Near | Medium | F = G + H + LOS |

*BFS optimal only for uniform step cost

### Line Algorithms

| Algorithm | Cells marked | Corner handling | Use case |
|-----------|-------------|----------------|---------|
| Bresenham | One per column | May skip | Pixel rendering |
| Adding diagonally | One + extra at corners | Catches some corners | Coarse occupancy |
| Collision detection | All touched | All corners caught | Robot ray casting |

### Motion Models

| Model | Inputs | Accuracy | Complexity |
|-------|--------|---------|-----------|
| Velocity (simple) | v, ω command | Low | Low |
| Velocity (circular arc) | v, ω command | Medium | Medium |
| Odometry (wheel encoder) | Wheel rotations | Higher | Medium |
| Odometry + IMU | Encoders + IMU | High | Higher |
| Sensor fusion | All sensors | Best | High |

---

*EE4308 — National University of Singapore*
*Notes compiled from course slides, expanded for self-study.*