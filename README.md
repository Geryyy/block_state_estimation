# Block State Estimation

## Purpose

This repository implements **state estimation for manipulated objects using factor graphs**, with a focus on **blocks that are grasped, moved, and assembled** by a robot.

It complements (but does not replace) the `world_model`:

- **world_model** → persistent memory, identity, semantics
- **block_state_estimation** → high-fidelity pose estimation while the block is *actively manipulated*

The code is **standalone C++**, built on **GTSAM**, and can be used independently or integrated into a larger robotics stack (e.g. ROS 2).

---

## Core Idea

> **When an object is grasped, perception alone is not enough.**

Once a block is in the gripper:
- vision becomes unreliable or unavailable
- pose must be inferred from **kinematics**, **contact**, and **local registration**

This repository models the problem as a **factor graph**:

- nodes represent object poses (SE(3))
- factors encode constraints from:
  - forward kinematics
  - ICP / local registration
  - priors and smoothness

The result is a **probabilistic pose belief (mean + covariance)** suitable for downstream use.

---

## Mathematical Model

### State Representation

Each block pose is represented as:

- **SE(3) pose** (`gtsam::Pose3`)
- uncertainty in the tangent space `se(3)`

GTSAM handles:
- nonlinear optimization on manifolds
- correct Jacobians
- marginal covariance extraction

---

### Factor Graph Structure

Typical factors include:

- **Prior factor** – initialization / anchoring
- **FK factor** – constraint from robot kinematics
- **Vision / ICP factor** – relative alignment to observations
- **Between factors** – temporal consistency

All factors operate directly on SE(3) using GTSAM’s Lie group machinery.

---

## Relation to the World Model

This repository deliberately **does not manage identity, persistence, or semantics**.

Instead:

- it estimates the pose of *one or more blocks* while they are being manipulated
- it outputs **pose marginals** (mean + covariance)

These results are intended to be fed into the `world_model` as authoritative updates when:

- a block is in state **GRASPED**
- or during precise placement / assembly

This strict separation avoids estimator conflicts and double-counting.

---

## Project Structure

```
block_state_estimation/
├── include/block_estimation/
│   ├── factor_graph/          # Factor graph definitions
│   │   ├── block_factor_graph.hpp
│   │   └── factors/           # Individual factor types
│   └── utils/                 # Helpers / conversions
├── src/
│   └── factor_graph/          # Implementations
├── examples/                  # Standalone demos
├── tests/                     # Unit tests
└── CMakeLists.txt
```

---

## Build & Run

### Dependencies

- **GTSAM** (modern layout, headers under `gtsam/linear`, `gtsam/geometry`, …)
- Eigen (via GTSAM)

### Build

```bash
cmake -S . -B build -DCMAKE_BUILD_TYPE=Debug
cmake --build build
```

### Examples & Tests

```bash
./build/manipulation_tracking
./build/test_factor_graph
```

---

## Design Principles

- **Estimator-only**: no persistence, no semantic state
- **Lie-group correct**: all math on SE(3)
- **Probabilistic output**: mean + covariance
- **Composable**: designed to plug into a world model or planner

---

## Intended Extensions

- additional factor types (contact, compliance, support planes)
- multi-block graphs
- tighter coupling with motion planning
- ROS 2 wrapper nodes

The factor-graph core is designed to remain stable as these are added.

---

## Philosophy

This repository answers one specific question:

> **Given all constraints while manipulating an object, what is its best pose belief?**

It deliberately does *not* answer:
- *Which object is this?*
- *How long should it exist?*
- *What should the robot do next?*

Those belong elsewhere.

---

If you use this together with `world_model`, you get a clean and powerful split:

- **factor graphs for precision**
- **world model for memory and semantics**

That separation is intentional — and central to the design.
