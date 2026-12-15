# Path Finding App

Interactive pathfinding lab: 2D and 3D maze generators and 23 pathfinding algorithms with animation, comparison and a replanning robot.

**Live demo:** [https://dstewart3919.github.io/path-finding-app/](https://dstewart3919.github.io/path-finding-app/)

## Features

- **2D maze view**: Draw walls and terrain, drag start/finish, step/pause/speed controls.
- **3D multi-floor maze view**: Explore multi-level mazes in 3D (powered by three.js).
- **Compare tab**: Race every algorithm side-by-side.
- **Replan tab**: D* Lite vs repeated A* in unknown terrain with a replanning robot.

## Algorithms

BFS, DFS, bidirectional BFS, Dijkstra, bidirectional Dijkstra, IDDFS, Bellman–Ford (SPFA), greedy best-first, A*, weighted A*, bidirectional A*, IDA*, Fringe search, beam search, ALT, jump point search (2D/3D), Theta*, Lazy Theta*, D* Lite, wall follower, Trémaux, dead-end filling, random mouse.

## Maze Generators

Recursive backtracker, Prim, Kruskal, Wilson, Aldous–Broder, hunt-and-kill, growing tree, binary tree, recursive division, Sidewinder, Eller, plus caves, rooms, weighted forest, random obstacles and empty field.

## How to run locally

No build step required. Just open `index.html` in a browser.

The only external dependency is three.js r128 loaded from cdnjs for the 3D view.

## Development

`index.html` is built from `src/`:

- `src/engine.js`: grids, maze generators and all search algorithms (pure JS, also runs in Node)
- `src/app.js`, `src/app.css`, `src/body.html`: the interface

Rebuild with `python3 build.py`. Run the correctness suite with `node test/run-tests.js`: it checks every optimal algorithm against Dijkstra on random 2D/3D grids, that generators make perfect mazes, and that D* Lite replanning matches a fresh optimum.
