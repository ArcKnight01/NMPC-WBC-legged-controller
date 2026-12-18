# Archived controller profiles

> **Status (2026-12-17):** archive. No launch file reads this folder (`controller_stack.launch.py` reads
> `config/presets/` only). Owner 2026-12-17: the live profiles are `default`, `experimental`, `blind`,
> `baseline_legubiao` and `baseline_hybrid`; "archive the unused ones as well".

Each folder is a profile exactly as it was in `config/presets/` on 2026-12-17, moved with `git mv` (history kept).
A `base` named in an archived `profile.yaml` refers to the profile's place in the chain at that time.

| Folder | What it was | Replaced by |
|---|---|---|
| [`legacy_default/`](legacy_default/README.md) | the profile `default` before 2026-12-17: the 2026-12-14 `sim_cupy_rough` chain (our swing curve, terrain contact normals, inner pyramid, map base preview) | `default` (the tuned settings, named robust until 2026-12-17) |
| `sim_blind/` | flat ground, no map, steady clocks (2026-12-06) | `blind` |
| `sim_blind_robust/` | `sim_blind` with the fall-audit fixes F1, F3-F6: stance-feet height plane, world-up contacts, outer pyramid, ros clocks (2026-12-06) | `blind` (flat ground instead of the stance-feet plane, which never stood with the MPC stand-up) |
| `sim_terrain_robust/` | `sim_blind_robust`'s WBC with the MPC reading the foothold plan (2026-12-06); the origin of `default` | `default` |
| `sim_cupy_rough/` | the CuPy rough-terrain profile, our swing curve (2026-12-06, 2026-12-10) | `legacy_default` (it was its chain) |
| `diag_cupy_rough_gt_odom/` | `sim_cupy_rough` on ground-truth odometry, for diagnosis | `odometry_source:=gt` with `default` |
| `diag_board_strict_ours/` | strict contact switches, contact max age 0.05 s, steady clocks: a diagnosis profile | none |

The settings table of `legacy_default` is traversability `docs/PROFILE_SETTINGS/archive/LEGACY_DEFAULT_SETTING.md`.
