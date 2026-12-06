# CLAUDE.md

## What this is
Code for "Next-Best-Sense: A Multi-Criteria Robotic Exploration Strategy for RFID Tags Discovery"
(RA-L 2020, LCAS). A standalone C++ grid-world simulator: a robot explores a 2D occupancy map (PGM),
choosing the next pose with a Multi-Criteria Decision Making (MCDM, Choquet-integral) utility over
five criteria -- information gain, travel distance, sensing time, RFID information gain, battery
status -- while a simulated RFID reader (radar model) builds per-tag probability maps. At the end the
estimated tag positions are compared to the ground truth (`config/tag_<map>_<n>.yaml`).
There is no ROS node; ROS is only used as a library provider (grid_map, cv_bridge) via CMake.

## Build
Needs ROS Melodic (grid_map_core/ros/cv, cv_bridge), OpenCV 3 (code uses `CV_LOAD_IMAGE_UNCHANGED`,
removed in OpenCV 4), yaml-cpp, Eigen3, Boost (random, unit_test_framework).
```
source /opt/ros/melodic/setup.bash
mkdir build && cd build && cmake .. && make -j3 mcdm_online_exploration random_walk random_frontier
```

## Run
`./build/mcdm_online_exploration <map.pgm> <res> <startY> <startX> <orient> <range> <fov> <coverage>
<threshold> <gridres> <tags.yaml> <freq> <txPower> <wIG> <wTD> <wST> <wRFID> <wBS> <result.csv>
<coverage.csv> <distance.csv> <ellipseXmin> <accuracy.csv> <use_mcdm>` (24 args; see README).
Starting poses per map: `scripts/test.sh`, `scripts/run_experiments_*_parallel.sh`.
Baselines: `random_frontier`, `random_walk` (same arguments). Always writes debug PNG/CSV maps to `/tmp/`.

## Architecture
- `mcdm.cpp` main loop: frontier candidates (`newray.cpp`), MCDM ranking (`mcdmfunction.cpp`,
  `Criteria/*`, weights via `Criteria/weightmatrix.cpp`), A* (`PathFinding/`), robot moves until
  coverage >= precision or battery is empty; `utils.cpp` holds the loop helpers, `findTags`, `printResult`.
- `RadarModel.cpp`: RFID received-power/phase model and Bayesian per-tag probability grids.
- `map.cpp`, `RFIDGridmap.cpp`: occupancy / planning / RFID grids loaded from PGM.
- `Images/*.pgm` five environments; `config/tag_*.yaml` 3 tag layouts each (10 tags).

## Docker (replication)
- `Dockerfile` (ros:melodic-ros-base-bionic, refreshes the expired ROS apt key), `.dockerignore`,
  `docker/run_demo.sh`.
- `docker build --progress=plain -t osrr/lcas__nbs:demo .`
- `docker run --rm --name osrr_nbs osrr/lcas__nbs:demo` runs NBS (MCDM) and the random-frontier
  baseline on INB_ENG and INB_3123, prints coverage/distance/battery/tag-accuracy and
  `[demo] RESULT: PASS|FAIL`. Env: `DEMO_MAPS`, `W` (5 weights), `TAGCFG`, `RUN_TIMEOUT`, `OUT`.

<!-- osrr-prebuilt-image -->
- Prebuilt image (instead of building): the fork's GitHub Actions workflow (`.github/workflows/osrr-docker.yml`)
  builds this Dockerfile on every push to `osrr-replication` and publishes it as a public package (linux/amd64):
  `docker pull ghcr.io/opensourceroboticsrepos/lcas__nbs:demo`
  `docker tag ghcr.io/opensourceroboticsrepos/lcas__nbs:demo osrr/lcas__nbs:demo`
  then use the same `docker run` command as above. The demo itself still runs locally (data/GPU as noted above).
