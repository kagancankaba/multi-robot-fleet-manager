# Multi-Robot Fleet Manager

A MATLAB App Designer application for multi-robot path planning, collision detection, and deadlock management on a binary occupancy grid. Supports multiple path planning algorithms and provides an interactive simulation environment.

## Features

- Interactive MATLAB GUI built with App Designer
- Two map generation modes: Random Map and Narrow Corridor
- 10 simultaneous robots with unique start/goal positions
- Three path planning algorithms: A*, Dijkstra, PRM
- Collision and deadlock detection and resolution
- Real-time velocity and wheel speed analysis

## Path Planning Algorithms

| Algorithm | Type | Notes |
|-----------|------|-------|
| A* Grid | Grid-based | Optimal, fast |
| Dijkstra | Grid-based | Optimal, exhaustive |
| PRM | Sampling-based | Probabilistic Roadmap |

## Collision & Deadlock Management

- **Wait** — Lower priority robot waits
- **Replan** — Lower priority robot replans around the other
- **Hybrid** — Wait first, then replan if deadlock persists
- Wait-For Graph (WFG) for deadlock detection
- Swap conflict detection for head-on collisions

## Map Types

- **Random Map** — Shape-based obstacles (rectangles, L-shapes, circles) with connectivity validation
- **Narrow Corridor** — Deliberately triggers deadlock scenarios for stress testing

## Technologies

- MATLAB
- MATLAB App Designer
- MATLAB Navigation Toolbox

## Files

- `FleetManager.m` — Full application source code
- `report.pdf` — Detailed project report with simulation results

## Usage

Open `FleetManager.m` in MATLAB and run. Requires Navigation Toolbox.