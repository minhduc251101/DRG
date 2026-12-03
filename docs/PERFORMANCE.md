# Performance & Code Optimizations

Summary of the performance and code-quality improvements applied to DRG while preserving **bit-identical** paper reproduction (`max |dT| = 0.00e+00` on the shipped `loop3_set4_5692` window).

## Benchmark (Before vs. After)

Measured on Linux (`Python 3.11.18`, `open3d==0.18.0`, `OMP_NUM_THREADS=1`, single process) via `uv`:

| Check | Before | After | Improvement |
|---|---|---|---|
| `uv run pytest tests/ -q` (12 unit tests) | `41.80 s` | `4.06 s` | **~10.3× faster** |
| `reproduce_windowed_sets.py` (`loop3_set4_5692`, 30 pairs, 40 RANSAC trials) | ~`30 s` (reference) | `12 s` | **~2.5× faster**, **30/30 bit-identical** (`max \|dT\| = 0.00e+00`, `TE = 0.0440 m`, `RE = 0.133°`, `PASSED`) |
| `uv run ruff check .` | `117` issues | **`0` issues** | `All checks passed!` |
| `uv run pylint src/drg` | `8.61 / 10` | **`9.78 / 10`** | `0` errors, `0` warnings |

## Key Optimizations

1. **$O(N^2) \to O(N)$ weighted SVD (`src/drg/solver.py`)**
   - Replaced `(A - a_mean) @ np.diag(w) @ (B - b_mean).T` with `((A - a_mean) * w) @ (B - b_mean).T`.
   - Eliminated allocating and multiplying an $N \times N$ dense diagonal matrix inside every Cauchy IRLS iteration (up to 10 iterations × 40 RANSAC trials per scan pair).

2. **C-level ball-query counting (`src/drg/descriptor.py`)**
   - Replaced `[len(n) - 1 for n in cKDTree(xyz).query_ball_point(xyz, radius)]` with `tree.query_ball_point(xyz, radius, return_length=True).astype(np.float64) - 1.0`, avoiding per-point Python list allocations.

3. **Tree & PointCloud caching in `PreparedScan` (`src/drg/registration.py`, `src/drg/correspondence.py`, `src/drg/solver.py`, `src/drg/descriptor.py`)**
   - Build `xyz_tree = cKDTree(kept[:, :3])` once per scan in `DRG.prepare()` and reuse it for both `neighbour_count()` and `same_position` lookup.
   - Skip redundant `copy.deepcopy(pcd)` inside `fpfh()` when `DRG.prepare()` owns the point cloud (`in_place=True`).
   - Cache `desc_tree` (`cKDTree`) and `pcd` (`o3d.geometry.PointCloud`) on `PreparedScan` so consecutive scan pairs reuse them instead of rebuilding twice per pair.

4. **Fast registration preset (`src/drg/params.py`)**
   - Added `DRGParams.fast()` (`ransac_trials=1`, ~13× faster per pair while agreeing to ~`1.8e-7 m` on windowed sets; paper default `ransac_trials=40` remains unchanged).

5. **ROS `Path` publishing guard (`nodes/drg_odometry_node.py`)**
   - Guarded `self.path_pub.publish(self.path)` with `if self.path_pub.get_num_connections() > 0:` to avoid $O(N^2)$ trajectory serialization overhead when running headless without RViz subscribers.

## Reproducing the Checks

```bash
uv sync
uv run ruff check .
uv run pylint src/drg
uv run pytest tests/ -q
uv run python scripts/reproduce_windowed_sets.py --datasets example/datasets.yaml --sets loop3_set4_5692
```
