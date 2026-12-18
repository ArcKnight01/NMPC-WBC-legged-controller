# Archived: legacy_default, the controller profile `default` before 2026-12-17

> **Status (2026-12-17):** archive. No launch file reads this folder (it is under `docs/`, which the package does not
> install). Owner 2026-12-17: "robust IS the new default": the profile named robust until then is now `default`
> (`config/presets/default/`), and this, the earlier default, is `legacy_default`.

These are the files of `config/presets/default/` as they were before that change.

Where they came from (NMPC git history):
- 2026-12-06, 2ff020f: the bringup simulation profiles `sim_blind`, `sim_blind_robust` and `sim_cupy_rough` in source.
- 2026-12-10, d3e00ca: `sim_cupy_rough` switched to our swing curve (building_blocks contacts, terrain-aware apex);
  2059078 moved the profiles to `config/presets/`.
- 2026-12-14, c2c365b: "One controller profile, default": `sim_cupy_rough` with every file of its chain
  (`sim_cupy_rough` -> `sim_blind_robust` -> `sim_blind`) copied in unchanged; 801b0ae deleted the 18 older profiles.
- 2026-12-15, 3adc272: `robust` added as the alternative, with `base: default` (it inherited
  `execution_interface.yaml` and `wbc_tuning.yaml` from here).
- 2026-12-17: robust became the default. The two inherited files moved unchanged into `config/presets/robust/`;
  this folder keeps the rest of the old default. Later that day `config/presets/robust/` was renamed
  `config/presets/default/` and the name robust retired.

The settings table of this profile is archived as `traversability/docs/PROFILE_SETTINGS/archive/LEGACY_DEFAULT_SETTING.md`.
