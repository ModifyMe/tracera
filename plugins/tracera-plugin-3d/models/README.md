# Bundled 3D models

Last-resort search root for `model3d(...)` paths (after explicit/workspace paths, `TRACERA_3D_MODEL_DIRS`
and the `KICAD*_3DMODEL_DIR` variables). Keep this directory small: only parametric, license-clean meshes
authored for Tracera belong here — vendor libraries should be referenced through the KiCad model
directories instead of being copied.

| File | Format | Triangles | Description |
|---|---|---|---|
| `tracera/m3_hex_standoff_5mm.stl` | binary STL | 20 | M3 hex standoff, 5.5 mm across flats, 5 mm tall (origin at board surface) |

Reference a bundled model by its path relative to this directory, e.g.
`model3d("tracera/m3_hex_standoff_5mm.stl")`.

Limits enforced by the loader: 5 MiB per file, 12 000 triangles per part (decimated above that),
no `..` path segments, no symlinks escaping the root.
