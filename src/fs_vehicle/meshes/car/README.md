# Car visual meshes

Drop the decimated car meshes here. These are used for the visual model only. The
physics collision stays as simple primitives (a box for the chassis, cylinders for the
wheels) so the simulation runs fast and stable.

## Files expected

| File | What it is | Target triangle count |
|---|---|---|
| `chassis_body.stl` | the car body with the wheels removed | 15,000 to 30,000 |
| `wheel.stl` | a single wheel (duplicated four times in the URDF) | 2,000 to 5,000 |

## Rules

- Binary STL.
- Keep the original CAD units (millimetres). The URDF applies `scale="0.001 0.001 0.001"`.
- Do not commit the full resolution CAD export. The raw car was about 8.45 million
  triangles and 403 MB, which will not load well in Gazebo and bloats the repo.

## Why the wheels are separate

The vehicle steers and spins its wheels, so each wheel has to be its own link in the
URDF. A single fused car mesh cannot do that. One wheel mesh is duplicated and placed at
the four wheel joints; the body mesh sits on the chassis link.

## Decimating

- Blender: File > Import > STL, add a Decimate modifier (Collapse, ratio about 0.005),
  Apply, then File > Export > STL (binary).
- MeshLab: Filters > Remeshing, Simplification, Quadric Edge Collapse Decimation, set the
  target faces to about 20000.
- Or re-export from CAD with a coarser STL tolerance (around 1 mm chord, 30 degrees).

The chassis CAD origin sits inside the body (bounding box roughly x -1.43 m to +1.81 m,
so the origin is offset toward the rear). The URDF mesh `origin` offset and `rpy` will be
tuned once the real meshes are in, so do not worry about re-centering them.
