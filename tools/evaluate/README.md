# Evaluating the vendor's map

Scripts that run the emulated S50 many times and score the map and the pose its
vendor software builds. They need your own firmware and Linux images
(`SWEEPERSIM_FIRMWARE`), Python 3 and a release build of `sweepersim` with
`tools/unicorn/build.sh` done. They run on macOS only. The Linux directory is
`SWEEPERSIM_LINUX_DIR`, by default two levels above the firmware image. A run is 15 virtual minutes; results go to
`target/validate/` (`SWEEPERSIM_RUN_ROOT`).

`SWEEPERSIM_MAP_DUMP=DIR` makes the S50's session write its maps to DIR every
`SWEEPERSIM_MAP_EVERY` virtual seconds (30 if not given); `run_once.sh` sets both.

| Script | What it does |
| --- | --- |
| `run_once.sh LABEL BINARY [options]` | One headless run of the scene in `SWEEPERSIM_SCENE`, with its events (`run.ndjson`) and map dumps |
| `run_many.sh NAME BINARY COUNT [options]` | COUNT runs with slightly different start poses, two at a time (`SWEEPERSIM_ENSEMBLE_JOBS`) |
| `vary_scene.py` | A copy of a scene with the start pose moved by a seed |
| `vary_robot.py` | A copy of a robot description with another noise seed |
| `summarize_run.py RUN_DIR` | Figures of one run, as JSON and Markdown |
| `score_slam.py` | Pose error of a matcher, from the output of `sweepersim-slam-replay` |
| `true_map.py` | The scene's true map at the height of the laser scanner |
| `run_log.py`, `map_fit.py` | Read by the scripts above: the run's events, and fitting a map to the scene |

The two `test_*.py` files need no image.
