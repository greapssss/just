# JUST

A tiny custom C++ / Win32 / OpenGL procedural destruction experiment.

## Controls
- Hold and drag **Left Mouse Button**: orbit the camera around the cube.
- Click **Left Mouse Button** without dragging: procedurally fracture and explode the cube.
- Mouse wheel: zoom.
- **R**: reset the cube.
- **Esc**: quit.

## Build (MSYS2 MinGW)
```bash
cmake -S . -B build -G Ninja
cmake --build build
```

The cube fracture, stone texture, smoke sprites, debris particles, and explosion sound are generated at runtime. No external art or audio assets are used.

This first prototype uses non-voxel convex Voronoi-style fracture cells. It is an experiment, not a finished physics engine.
