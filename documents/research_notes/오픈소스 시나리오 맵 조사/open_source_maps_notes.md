> 2026-12-01 웹 조사 노트 원문 (영문). 저장소 · 논문을 읽어 확인한 것이고, 어느 월드도 Gazebo 에 올려 보지 않았다.
> 확인하지 못한 항목은 6 절에 있다. 다시 열어 확인했을 때 `hector_nist_arenas_gazebo` 에는 `catkin` 브랜치만 보였다
> (본문의 `ros2` 브랜치 언급은 확인되지 않은 것으로 볼 것). 요약은 저장소 루트의 `kangjun_task.md` 2-7 절.

# Open-source maps / worlds for evaluating an energy-aware 2.5D planner for a ground–aerial hybrid robot

Research notes. Web research only, accessed 2026-12-01. Nothing was built or simulated.

Conventions used below

- "Source" = a URL that was actually opened (web page, raw file, or public metadata API).
- "Measured" = computed by me from the raw file at the given URL (counting SDF geometry tags, reading `<size>` values, pose extents). Collision and visual geometry are both counted, so box counts are roughly 2x the number of obstacles.
- "Not verified" = I could not confirm it; treat as unknown.
- Target use: Gazebo Harmonic (gz-sim 8) + ROS 2 Jazzy + Nav2; planner on a 2.5D height map (0.05 m cells); wanted features are low steps (cm), medium obstacles (0.1–1.5 m), tall walls (ceiling about 2.5 m), 1.2 m passages, dead ends, multi-room / corridor / warehouse / disaster-arena layouts, about 20–30 m across.

---

## 1. Ranked shortlist (overview)

| # | Candidate | License | Format | Height variety | Low steps (cm) | Harmonic | Conversion effort |
|---|---|---|---|---|---|---|---|
| 1 | World Collection (43 worlds + seeded generator) | Apache-2.0 | SDF 1.9 for gz-sim 8, primitive boxes (cylinders in forests) | Partial: 2.0 m walls, 1.2 m clutter blocks, warehouse 1.2–4.0 m | No | Native | None for Gazebo; trivial for height map |
| 2 | NIST / RoboCup Rescue arena models (Hector arenas + Fuel NIST models) | BSD (package.xml) / CC0 (Fuel models) | Gazebo Classic SDF 1.4 worlds, mesh elements on a 1.2 m lattice; 42 XML layout files | Yes: 1.2 m and 2.4 m walls, ramps 178/339 mm, step fields up to 0.5 m | Yes: 10 cm curb bars, 15 / 26.5 cm hurdles | Not verified (Classic worlds; a `ros2` branch exists) | Medium: rebuild from layout XML with boxes or CC0 Fuel models |
| 3 | Random-forest map generator used by TABV / AGRNav / HE-Nav | GPL-3.0 (TABV repo); AGRNav and HE-Nav repos: not stated | ROS 1 node, point cloud at 0.1 m | Medium only: pillars 0.8–1.25 m, barrier 1.0 or 1.5 m | No | n/a (not a Gazebo world) | Small: re-implement the sampling or project the cloud to max-z |
| 4 | kr_param_map (parameterized map generator) | BSD-3-Clause | ROS 1 / ROS 2 node, point cloud, 30 x 30 x 3 m default | Not verified per obstacle | No | n/a | Small: max-z projection of the saved clouds |
| 5 | BARN (300 worlds) | MIT (challenge repo); dataset page: not stated | Gazebo Classic SDF 1.6, cylinders r 0.075 m, h 1 m | No (uniform 1 m) | No | Jazzy port with a Harmonic patch script | Small for planner-only (scale + assign heights) |
| 6 | MovingAI 2D grids | Open Data Commons Attribution License | ASCII occupancy grids, mostly 512 x 512 | No (2D) | No | n/a | Small for mazes (fit at 0.05 m per cell); room maps have 1-cell doors and need rescaling or door widening; heights by rule |
| 7 | HouseExpo (35,126 floor plans) | MIT | JSON wall vertices in metres | No (2D) | No | n/a | Small: rasterize polygons, assign heights by rule |
| 8 | AWS RoboMaker worlds (+ Harmonic port in EasyNav playgrounds); Clearpath office / construction / warehouse | MIT-0; BSD-3-Clause | Mesh (.dae) worlds; Clearpath is Harmonic-native | Yes (furniture, shelves, clutter) but inside meshes | Not verified | EasyNav port and Clearpath: yes | Medium: mesh rasterization |
| 9 | TurtleBot4 maze, TurtleBot3 house | Apache-2.0 | Primitive boxes; TB4 maze is SDF 1.8 for gz-sim | TB4 maze: 1 m and 2 m walls; TB3 house: 0.02–2.5 m boxes | TB3 house has 2–6 cm boxes (their role not verified) | TB4 maze native | None / trivial |
| 10 | Isaac Lab height-field terrain generators | BSD-3-Clause | numpy height fields (discrete obstacles, stairs, stepping stones) | Yes (configurable) | Yes (configurable) | n/a | Small: copy the generator functions |
| 11 | CMU autonomous exploration environments | BSD (package.xml); mesh archive licence not stated | Meshes + preview point cloud; `jazzy` branch uses ros_gz_sim | Yes (real-looking indoor) | Not verified | `jazzy` branch depends on ros_gz_sim | Medium–high: 100 m+ scale, crop + rasterize |
| 12 | DARPA SubT virtual worlds | Apache-2.0 (repo), CC BY 4.0 (sampled Fuel model) | Mesh tiles on Fuel, Ignition Dome / Fortress | Yes | Not verified | Third-party project reports running one world in Harmonic | High: 600 m – 6 km worlds, mesh tiles |

---

## 2. What hybrid air–ground navigation papers actually used (most important for justifying map choice)

Finding: there is no shared benchmark. Every paper I could open built its own environment, and the dominant pattern is a 20 x 20 m random-obstacle map from one inherited generator plus one barrier that forces a flight segment. I found no benchmark made specifically for drive+fly (or wheel+leg) path planning.

| Paper | Environment reported in the paper | Released? |
|---|---|---|
| Zhang et al., "Autonomous and Adaptive Navigation for Terrestrial-Aerial Bimodal Vehicles" (TABV), RA-L / ICRA 2022 | "20×20×3m simulation environment with 80 randomly deployed obstacles"; "We also set up a huge barricade between the starting and goal positions, requiring the robot to fly over it"; 50 runs per algorithm; start–goal 16 m; baseline Fan et al. Real maze with obstacles "about 60cm in height". | Code yes (GPL-3.0), including the map generator |
| Wang et al., AGRNav, ICRA 2024 | 20 x 20 x 5 m square room and 3 x 30 x 5 m corridor, "filled with random obstacles"; "100 trials with varying obstacle placements"; baselines Fan et al., Zhang et al. (TABV), OPNet; metrics success rate, time, path length, power. | Code yes (no licence in repo); generator file identical to TABV's |
| Wang et al., HE-Nav, RA-L 2024 | "a densely cluttered 20m×20m×5m square room, featuring 80 walls and 20 rings" and "3m×30m×5m corridor, containing 60 walls and 10 rings"; "100 trials with varied obstacle placements"; baselines TABV, AGRNav. | Code yes (no licence in repo); same generator with two changed lines |
| Wang et al., OMEGA, RA-L 2025 | 20 x 20 x 5 m; 100 trials with 80 walls + 20 rings, 100 trials with 80 moving cylinders + 20 rings; baselines AGRNav, TABV. | Only the perception network repo (Occ-Mamba) is public; `github.com/jmwang0117/OMEGA` returned 404 |
| Zhang et al., TABV with passive wheels, IROS 2023 | Benchmarks on real hardware; one simulated test in "a 50m×50m dense simulation environment" with "randomly arranged obstacles", 500 randomized tests. | No code link found |
| Gao et al., "Autonomous Exploration with Terrestrial-Aerial Bimodal Vehicles", arXiv 2025 | 15 x 15 x 6 m two-story house built in Minecraft; 40 x 16 x 2 m office-like area "completely separated by a 1 m high partition wall" (figure caption says 0.5 m); a "one-way" scene. | No code link found |
| Fan et al., "Autonomous Hybrid Ground/Aerial Mobility in Unknown Environments", IROS 2019 | Real enclosed test course: "The walls are 1.5m high and removable obstacles are 0.4m high"; corridor width 1.2 m; circuit about 18 m; hairpin turns. | No environment released (real course) |
| Sharif et al., HyFDR energy-efficient A*, ICINCO 2018 | Custom Gazebo world built from 1 m blocks ("The height, length and the width of each building block of obstacle is one meter"), start–goal 9 m, three test cases (boundary wall, wall between start and goal, rough terrain), 3D node grid. | No |
| Rajput, M4 thesis (2.5D elevation map + multi-modal A* with energy costs), 2023 | Custom Gazebo worlds: a step environment, an enclosed square of boxes with gaps too small for driving, a maze; elevation map from elevation_mapping_cupy. | Not verified (no link found in the text read) |
| Liu et al., disturbance-aware planning for air-land bimodal vehicles, arXiv 2025 | Three simulated disturbance scenarios (urban crosswind, high-resistance terrain, extreme wind); baseline Zhang et al. | No |
| Li et al., energy-efficient air–ground actuation on stair-like terrain, arXiv 2026 | Isaac Lab, 10 x 10 m tiles, inverted pyramid staircase, step heights "from 0.01 m (nearly flat) to 0.126 m". | No code link found |
| Wang et al., modal switching point optimization, arXiv 2023 | Simulation on a field digital elevation model (abstract only read). | Not verified |

What the released generator actually produces (read from source and launch files)

- Same file `random_forest_sensing.cpp` in the three public repos. TABV and AGRNav copies are byte-identical; HE-Nav differs in two lines (pillar column height fixed to 8 cells; barrier height 1.5 m instead of 1 m).
- TABV launch defaults: map 20 x 20 x 5 m, resolution 0.1 m, `p_num` 80 pillars, `c_num` 0 rings, pillar width 0.8–1.2 m, pillar height 0.8–1.25 m, seed -1 (random).
- A hard-coded barrier: 0.2 m thick, 20 m long, 1.0 m high across x = 0.
- So with the released defaults every obstacle is medium height (0.8–1.5 m): no cm-level steps and no wall too tall to fly over. The papers themselves do not state obstacle heights, so the parameters used for the published tables are not verified. Fan et al.'s real course (1.5 m walls, 0.4 m obstacles, 1.2 m corridors) is the closest published precedent for mixed heights and narrow passages.

Sources

- https://github.com/ZJU-FAST-Lab/Terrestrial-Aerial-Navigation (licence "GPL-3.0 license"; README "The source code is released under GPLv3 license")
- https://raw.githubusercontent.com/ZJU-FAST-Lab/Terrestrial-Aerial-Navigation/main/src/uav_simulator/map_generator/src/random_forest_sensing.cpp
- https://raw.githubusercontent.com/ZJU-FAST-Lab/Terrestrial-Aerial-Navigation/main/src/TIE_navigation/plan_manage/launch/kino_replan.launch
- https://raw.githubusercontent.com/ZJU-FAST-Lab/Terrestrial-Aerial-Navigation/main/src/TIE_navigation/plan_manage/launch/simulator.xml
- https://arxiv.org/abs/2109.04706 and https://ar5iv.labs.arxiv.org/html/2109.04706
- https://github.com/jmwang0117/AGRNav and https://arxiv.org/html/2403.11607v1
- https://raw.githubusercontent.com/jmwang0117/AGRNav/main/src/uav_simulator/map_generator/src/random_forest_sensing.cpp
- https://github.com/jmwang0117/HE-Nav , https://jmwang0117.github.io/HE-Nav , https://arxiv.org/html/2410.05079
- https://raw.githubusercontent.com/jmwang0117/HE-Nav/HEAD/src/simulator/map_generator/src/random_forest_sensing.cpp
- https://arxiv.org/html/2408.10618v2 , https://jmwang0117.github.io/OMEGA/ , https://github.com/jmwang0117/Occ-Mamba
- https://arxiv.org/html/2403.00322 , https://arxiv.org/html/2507.21338 , https://arxiv.org/html/2508.05972
- https://arxiv.org/pdf/2009.05631 (Fan et al., section "Test Environment")
- https://www.scitepress.org/papers/2018/69126/69126.pdf (HyFDR)
- https://ar5iv.labs.arxiv.org/html/2308.13972 (M4 thesis), https://arxiv.org/abs/2512.11876 (second M4 thesis, abstract only)
- https://arxiv.org/html/2603.26687v1 , https://arxiv.org/abs/2305.08178

---

## 3. Per-candidate details

### 3.1 World Collection

- URL: https://github.com/mertgulerx/world-collection
- Licence: README "This project is released under the Apache-2.0 License." Each world folder also carries an Apache-2.0 LICENSE. RP1 has a NOTICE saying it is a clean rebuild of a known office floor layout and that "No data from the source is included".
- Format: README "The SDF files are SDF 1.9 for Gazebo Harmonic (gz-sim 8)". Measured on 16 worlds: collision geometry is only `<box>` (plus `<cylinder>` tree trunks in the forest family); no meshes, no external URIs. Each world has a `world.yaml` with generator parameters, start poses and measured descriptors, and plan data as rectangles.
- Count and size: README says "43 Gazebo Simulation worlds" and the tree has 43 world folders / SDF files (the forum announcement and CITATION.cff say 42). Families: SC single-challenge (10), P pilot (2), F generated families (25: mazes, offices 30 x 20 or 50 x 30 m, warehouse aisles 30 x 20 or 60 x 40 m, forests, city blocks), RP real places (3), MO moving objects (2), LS large scale (1, 500 x 500 m).
- Relevant worlds: SC2a "A 1.2 m corridor between two halls"; SC3 "Eight dead-end branches"; SC4 "Ten rooms off a corridor" (narrowest 1.2 m); SC7a / SC7b "45 / 90 blocks in a 30 × 30 m field" (narrowest 1.0 / 0.98 m); SC8 zigzag "One long folded corridor"; F2 offices "Corridors are 2 m wide and doors 1.2 m"; F3 aisles 1.5 m or 3.0 m; RP2 "A 56 × 36 m warehouse with rack aisles, a loading-dock staging area ... and a small two-room office".
- Heights (measured `<size>` z values): most worlds have 2.0 m walls only (SC1, SC2a, SC3, SC5, SC6, SC8, F1 maze, F2 office, F3 aisles, P1). SC7a / SC7b: 1.2 m blocks inside 2.0 m walls (`block_height_m: 1.2` in world.yaml). RP2 warehouse: 1.2, 1.5, 2.0, 2.5, 3.0, 4.0 m. F4 forest: 4.0 m trunks, 1.5 m boulders, 3.0 m walls. F5 urban: 3.0 and 6.0 m. No obstacle lower than 1.2 m in the worlds inspected, so no cm-level steps.
- Generator: README "Building the same world twice gives identical files"; seeded; Python 3.12 + numpy / scipy; `python -m worldgen build`. RP3 cannot be rebuilt; LS1 takes about an hour.
- Conversion work: none for Gazebo. For the height map, rasterize boxes directly. Two adjustments to plan: (1) walls are 2.0 m, below a 2.5 m ceiling, so either treat them as no-fly or raise them; (2) thresholds / low steps must be added (the generator and world.yaml expose heights as parameters).
- Harmonic: native.
- Papers that used it: none found. The repository's CITATION.cff gives DOI 10.5281/zenodo.23460686 (Zenodo page not opened). Announced 2026-10-18; at access time the page showed 32 stars and 19 commits, so it is a young single-author project. Pin a commit.
- Sources: repo page above; https://raw.githubusercontent.com/mertgulerx/world-collection/HEAD/README.md ; https://raw.githubusercontent.com/mertgulerx/world-collection/HEAD/worlds/SC7b_clutter_field_high/world.yaml ; raw SDF files under `worlds/<name>/<name>.sdf` ; https://discourse.openrobotics.org/t/42-gazebo-harmonic-simulation-worlds-for-navigation-exploration-and-slam-workflows/58934

### 3.2 NIST / RoboCup Rescue arena models

(a) hector_nist_arenas_gazebo

- URL: https://github.com/tu-darmstadt-ros-pkg/hector_nist_arenas_gazebo
- Licence: no LICENSE file; each `package.xml` says `<license>BSD</license>`.
- Contents (default branch `catkin`): `hector_nist_arena_elements` (element meshes), `hector_nist_arena_worlds` (57 `.world` files, 42 `.raf` layout files), `hector_nist_arena_designer` (GUI). A `ros2` branch exists; its last commits are dated 2026-01-21 ("Initial version that runs in ros2", "Updated format of exported world files").
- Format: Gazebo Classic SDF 1.4 (one file is 1.7). Worlds are lists of static mesh elements (`file://small_wall.dae` etc.) plus a few boxes. Measured: pose coordinates lie on a 0.6 m lattice (1.2 m cells with walls on cell edges).
- Layout files: `.raf` is plain XML, e.g. `<element type="small_wall" rotation="270" x="0" y="0"/>`. Element heights are given in each element's `properties.xml`: small wall 1.2 m, tall wall 2.4 m, half ramp 178 mm, full ramp 339 mm, elevated ramps 256 mm, step field 0.5 m, elevated floor 1.2 m, stairs 1200 mm, wooden block 0.1 m, PVC pipe 0.6 m, barrels 1.2 / 2.4 m.
- Worlds worth looking at: `maze_10m_x_14m`, `exploration_eval_arena` (about 17 x 11 m by pose extent), `go2015_arena` (about 14.5 x 17.7 m), `rc_2015_arena_big`, `rc_2016_arena_exp5`, and `pose_prediction_benchmark/{hurdles,curb,continuous_ramps,elevated_ramps}`. Measured boxes: hurdles 2.4 x 1.2 x 0.15 m and 2.4 x 1.2 x 0.265 m; curb bars 2.44 x 0.1 x 0.1 m.
- Features: this is the only candidate that natively has all three height classes in one arena style: 10–26.5 cm steps, 1.2 m walls (can be flown over under a 2.5 m ceiling), 2.4 m walls (cannot), and 1.2 m lanes.
- Conversion: for Gazebo Harmonic, either port a `.world` (fix mesh URIs, add gz-sim system plugins) or regenerate from `.raf` using boxes. For the height map, read `.raf` and stamp a box per element with the listed height; ramps and step fields need a rule (or mesh rasterization).
- Harmonic compatibility: not verified.
- Papers: Oehler and von Stryk, "Accurate Pose Prediction on Signed Distance Fields for Mobile Ground Robots in Rough Terrain", SSRR 2023 — "We use four different arenas of the RoboCup rrl for evaluation" (Continuous Ramps, Curb, Hurdles, Elevated Ramps) in Gazebo; Curb is "three 10×10 cm bars", Hurdles "15 cm and 26.5 cm steps". These names match the `pose_prediction_benchmark` worlds in the repo; the paper does not link the world files explicitly.
- Sources: repo page; https://raw.githubusercontent.com/tu-darmstadt-ros-pkg/hector_nist_arenas_gazebo/catkin/hector_nist_arena_worlds/package.xml ; `.../hector_nist_arena_elements/elements/<element>/properties.xml` ; `.../hector_nist_arena_worlds/arenas/maze_10m_x_14m.raf` ; `.../hector_nist_arena_worlds/worlds/*.world` ; https://arxiv.org/html/2405.02121v1

(b) NIST arena element models on Gazebo Fuel

- URLs: https://fuel.gazebosim.org/1.0/OpenRobotics/models/NIST%20maze%20wall%20120 (also "NIST maze wall 240", "NIST elevated floor 120", "NIST simple ramp 120", "NIST stairs 120", "NIST fiducial barrel", "NIST maze wall triple holes 120")
- Licence (Fuel metadata): "Creative Commons Zero v1.0 Universal".
- Descriptions: "1.2m high NIST standard test arena maze wall", "2.4m high NIST standard test arena maze wall".
- Format: SDF 1.5 models with mesh collision. Being Fuel models they can be referenced by URI from a gz-sim world; loading in Harmonic was not tested.

(c) Related, lower priority

- ICRA 2026 LRC Arena Dataset (real arena scans): https://zenodo.org/doi/10.5281/zenodo.23002951 — "Creative Commons Attribution 4.0 International"; two coloured point clouds of the arena (flat and inclined) plus ROS 2 bags; 5.2 GB. Could be rasterized into a real 2.5D height map with ramps, K-rails, pallets and step fields. Small area (lanes are 2.4 x 4.8 m per the companion paper).
- SPARC paper (SSRR 2026): https://arxiv.org/html/2611.15443v1 — describes the 2026 arena lanes (Gravel, K-Rails, Stepfield, Rotating Ramps, Center, Pipes and Pallets, Doors, Stairs, Avoid, Maze; maze "1.2 m × 1.2 m cells with walls up to 2.4 m high") and MuJoCo terrain assets in https://github.com/STAR-Explorer-Robotics/Robocup_system . Not Gazebo; repository licence is per-component and unclear.

### 3.3 Random obstacle map generators from aerial planning research

- TABV / AGRNav / HE-Nav generator: see section 2. Licence GPL-3.0 for the TABV repository; AGRNav and HE-Nav repositories show no licence.
- EGO-Planner: https://github.com/ZJU-FAST-Lab/ego-planner — README "The source code is released under GPLv3 license"; same `random_forest` node with pillars and rings (`ObstacleShape/lower_hei` 0.0, `upper_hei` 3.0, pillar width 0.5–0.7 m, default map 40 x 40 x 3 m). The generator package's own `package.xml` says `<license>TODO</license>`.
- Fast-Planner: https://github.com/HKUST-Aerial-Robotics/Fast-Planner — GPL-3.0 at repository level; same generator.
- mockamap: https://github.com/HKUST-Aerial-Robotics/mockamap — no LICENSE file; `package.xml` says `<license>GPLv3</license>`. Map types from the launch file: Perlin-noise 3D, random boxes, 2D maze ("still developing"), 3D maze. Output is a point cloud, resolution 0.1 m, default 10 x 10 x 3 m. HE-Nav also vendors it.
- Format and conversion: these publish `sensor_msgs/PointCloud2`, not Gazebo worlds. For planner-only runs, either run the node and project to max-z per cell, or re-implement the sampling directly on the height grid. For Gazebo, write the sampled pillars as SDF boxes.
- Harmonic: not applicable (ROS 1 nodes).
- Papers: TABV, AGRNav, HE-Nav, OMEGA (section 2); EGO-Planner (RA-L, https://arxiv.org/abs/2008.08835, as listed in its README).
- Sources: raw launch files `.../ego-planner/master/src/planner/plan_manage/launch/simulator.xml` and `run_in_sim.launch`; `.../Fast-Planner/master/fast_planner/plan_manage/launch/simulator.xml`; `.../mockamap/master/launch/mockamap.launch` and `package.xml`.

### 3.4 kr_param_map

- URL: https://github.com/KumarRobotics/kr_param_map
- Licence: LICENSE file "BSD 3-Clause License".
- What it is: "A parameterized map generator for planning evaluations and benchmarking (ROS1 & ROS2 compatible)". Structured generator with ratios for cylinders, circles (rings), gates, ellipsoids, polygons; also reads PNG images, PCD files and rosbags; maze images from a separate maze generator; a dataset mode that saves many maps (`dataset/samples_num`, default 10000 in the launch file).
- Defaults (launch file): 30 x 30 x 3 m, resolution 0.1 m, seeded.
- Features: matches the 20–30 m scale and a ~3 m ceiling. Whether obstacle heights vary below the ceiling was not verified. README: "The 2D image map is converted into 3d, with z-axis having the same content" (so image maps are full-height).
- Conversion: needs ROS to run (main branch ROS 1; `ros2` branch badge says Humble). Output point cloud → max-z projection.
- Paper: Shao et al., "Design and Evaluation of Motion Planners for Quadrotors in Environments with Varying Complexities", ICRA 2024 (DOI 10.1109/ICRA57147.2024.10610207, as given in the README).
- Sources: https://raw.githubusercontent.com/KumarRobotics/kr_param_map/main/README.md ; `.../main/param_env/launch/structure_map.launch` ; `.../main/LICENSE`

### 3.5 BARN (Benchmark for Autonomous Robot Navigation)

- URLs: https://www.cs.utexas.edu/~xiao/Research/BARN/BARN.html ; https://github.com/Daffan/the-barn-challenge ; https://github.com/dperille/jackal-map-creation ; https://github.com/Saadmaghani/The-Barn-Challenge-Ros2
- Licence: dataset page states none. `the-barn-challenge` repo: "MIT License, Copyright (c) 2022 Zifan Xu" (it contains the 300 worlds under `jackal_helper/worlds/BARN/`). Generator repo: none stated. ROS 2 repo: none stated.
- Format: Gazebo Classic SDF 1.6. Measured on `world_100.world`: 247 cylinders, all radius 0.075 m and length 1 m, on a 0.15 m lattice; corridor 4.5 m wide, about 9.6 m long, with a 30 x 30 cell (4.5 x 4.5 m) obstacle field at one end. The dataset zip also has occupancy grids, C-space grids, path files, five difficulty metrics, and pgm / yaml maps (per the dataset page).
- Count: 300 static worlds, plus 60 DynaBARN worlds in the challenge repo. Generator: cellular automaton, "12 different sets of cellular automaton parameters".
- Features: dense clutter, narrow gaps, ordered by difficulty. Uniform height, no rooms, very small scale.
- Conversion: for planner-only use, upscale (the lattice is 0.15 m; a factor of 4–5 gives about 20 m) and assign heights by rule. For Gazebo the worlds are already primitives.
- Harmonic: the ROS 2 repo README says "The BARN Challenge has been updated for ROS2 Jazzy" and contains `gz_harmonic_world_patcher.py`, whose docstring reads "Used to convert BARN world files from gazebo-classic to gazebo harmonic". Marked "a repository under work".
- Papers: Perille et al., "Benchmarking Metric Ground Navigation", SSRR 2020 (https://arxiv.org/abs/2008.13315); the BARN Challenge series at ICRA (https://people.cs.gmu.edu/~xiao/Research/BARN_Challenge/BARN_Challenge26.html).

### 3.6 MovingAI 2D grid benchmarks

- URL: https://movingai.com/benchmarks/grids.html
- Licence: "All data is made available under the Open Data Commons Attribution License". Game maps: BioWare "giving permission for their maps to be distributed for research purposes".
- Sets opened: rooms — 40 maps, 512 x 512; mazes — 60 maps, 512 x 512 (`maze512-N-i`, N in 1, 2, 4, 8, 16, 32); random — 70 maps, 512 x 512 (10–40 % in the file names); street maps — 90 maps (10 cities x 3 x sizes 256 / 512 / 1024); plus game maps and a 3D voxel set (https://movingai.com/benchmarks/voxels.html, same licence).
- Format: ASCII grid maps with scenario files. 2D only.
- Measured on sample maps (downloaded `*.map.zip`): walls are 1 cell thick everywhere. `maze512-32-0` has 32-cell corridors, `maze512-16-0` has 16-cell corridors. Room maps have 1-cell-wide doors: `8room_000` has 7-cell rooms, `32room_000` 31-cell rooms, `64room_000` 63-cell rooms.
- Conversion: the scale decides usability. At 0.05 m per cell a 512 x 512 maze is 25.6 m across and `maze512-32` gives 1.6 m corridors (use 0.075 m per cell with `maze512-16` for 1.2 m corridors); these fit directly. Room maps do not: a 1-cell door is 5 cm at that scale, so either set one cell to about the door width (1.2 m, then crop a 20–25 cell window) or widen the doors when rasterizing. Heights must then be assigned by rule; there is no real geometry behind the cells, so the rule is your design decision and must be reported.
- Paper to cite (requested on the page): Sturtevant, "Benchmarks for Grid-Based Pathfinding", Transactions on Computational Intelligence and AI in Games 4(2), 2012.
- Sources: https://movingai.com/benchmarks/room/index.html ; https://movingai.com/benchmarks/maze/index.html ; https://movingai.com/benchmarks/random/index.html ; https://movingai.com/benchmarks/street/index.html ; sample files `https://movingai.com/benchmarks/room/8room_000.map.zip`, `.../room/32room_000.map.zip`, `.../room/64room_000.map.zip`, `.../maze/maze512-16-0.map.zip`, `.../maze/maze512-32-0.map.zip`

### 3.7 HouseExpo

- URL: https://github.com/TeaganLi/HouseExpo
- Licence: MIT (sidebar and README).
- Format: JSON per house; `verts` — "each element (x, y) represents a vertex location (in meter)"; bounding box; room categories. Data ships as `json.tar.gz` in the repo. "The dataset contains 35,126 2D floor plans with 252,550 rooms in total". Built on the SUNCG dataset (the current availability / legal status of SUNCG was not checked).
- Features: real residential room / door layouts at true scale. Walls only (no furniture), 2D.
- Conversion: rasterize the wall polygons at 0.05 m, assign wall height = ceiling, and add thresholds / furniture by rule.
- Paper: Li et al., "HouseExpo: A Large-scale 2D Indoor Layout Dataset for Learning-based Algorithms on Mobile Robots", arXiv:1903.09845 (repo header labels it IROS 2020).

### 3.8 AWS RoboMaker worlds and their gz-sim port

- URLs: https://github.com/aws-robotics/aws-robomaker-small-warehouse-world (also `-small-house-world`, `-hospital-world`, `-bookstore-world`); Harmonic port: https://github.com/EasyNavigation/easynav_playgrounds
- Status: all four AWS repositories are archived (2026-07-21); the default branch `archive` holds only a README; the content is on the `ros1` / `ros2` branches.
- Licence: LICENSE on the `ros2` branch is the MIT No Attribution text ("Permission is hereby granted, free of charge ... without restriction ..."; no attribution clause). The EasyNav index page labels these worlds MIT-0.
- Format: Gazebo Classic SDF 1.6 world built from mesh models (checked one model: `.dae` collision and visual meshes; the warehouse branch holds 28 `.dae` files for 14 models). Small warehouse has `small_warehouse.world` and `no_roof_small_warehouse.world`, plus a 0.05 m occupancy map (`maps/005/map.yaml`, origin [-7.0, -10.5], so roughly 14 x 21 m). Hospital has one-, two- and three-floor worlds. Small house has a pgm map.
- Features: shelves, desks, pallet jack, buckets, clutter, trash cans — realistic mixed heights, but all inside meshes.
- Harmonic: the EasyNav playgrounds repository (README requires "Gazebo Harmonic or newer", "Jazzy and later distributions") ships `small_house.world` and `small_warehouse.world` and attributes them to "AWS RoboMaker's small house and small warehouse (MIT-0)". I found no Harmonic port of the hospital or bookstore worlds.
- Conversion: mesh rasterization (ray-cast or vertex binning) to get heights; or accept the supplied 2D map and lose heights.
- Papers: not checked.
- Sources: raw LICENSE and world files on the `ros2` branch; https://index.ros.org/r/easynav_playgrounds/

### 3.9 Clearpath worlds

- URLs: https://github.com/clearpathrobotics/clearpath_simulator (branch `jazzy`); older https://github.com/clearpathrobotics/cpr_gazebo (branch `noetic-devel`)
- Licence: clearpath_simulator BSD-3-Clause (sidebar). cpr_gazebo has no LICENSE file; its packages declare `<license>BSD</license>`.
- Format: office, construction and pipeline are a few large `.dae` meshes referenced from a short SDF 1.4 file. Worlds on `jazzy`: construction, office, orchard, pipeline, solar_farm, warehouse. Office: "narrow hallways, doorways, meeting rooms, and loading docks"; construction: same floor plan "with non-solid walls and debris piles".
- Licence caveat for `warehouse.sdf`: it is assembled from Fuel models (shelves, barriers, chairs, people, and `OpenRobotics/models/Warehouse`). The Fuel metadata for that Warehouse model says "Creative Commons Attribution Non Commercial No Derivatives 4.0 International", so the repository's BSD-3-Clause does not cover it.
- Harmonic: yes — docs: "The Clearpath simulator uses Gazebo Harmonic".
- cpr_gazebo extras (Classic only): obstacle world with "non-planar ground geometry", inspection world, agriculture world.
- Conversion: mesh rasterization. Sizes not stated on the pages read.
- Sources: repo pages; https://docs.clearpathrobotics.com/docs/ros/tutorials/simulator/overview

### 3.10 Small primitive-based worlds shipped with common stacks

- TurtleBot4 `maze.sdf`: https://github.com/turtlebot/turtlebot4_simulator (branch `jazzy`, Apache-2.0). Measured: SDF 1.8, boxes only, 20 x 20 m, 36 inner walls 1 m high and a 2 m high border (four boxes only 0.01 m thick). Inner walls can be flown over; the border needs a rule under a 2.5 m ceiling, and its 0.01 m thickness needs care when rasterizing at 0.05 m.
- TurtleBot3 house: https://github.com/ROBOTIS-GIT/turtlebot3_simulations (branch `jazzy`, Apache-2.0). Measured on `turtlebot3_house/model.sdf`: SDF 1.6, about 15 x 10.6 m, 194 box tags with z sizes 0.02, 0.03, 0.04, 0.06, 0.5, 0.74, 0.8, 1.0, 1.02, 1.2, 2.0, 2.5 m, plus 10 mesh tags for small props. What the thin 2–6 cm boxes represent was not checked.
- Nav2 minimal simulation: https://github.com/ros-navigation/nav2_minimal_turtlebot_simulation (Apache-2.0): `depot.sdf` (one Fuel model, `OpenRobotics/models/Depot`) and `warehouse.sdf` (the same Fuel-model scene as Clearpath's warehouse, including `OpenRobotics/models/Warehouse`).
- Fuel licences sampled: "Depot" (OpenRobotics) — "Creative Commons Attribution 4.0 International"; "Tugbot in Warehouse" world and "Warehouse" model — "Creative Commons Attribution Non Commercial No Derivatives 4.0 International" (the NoDerivatives term is worth noting before converting it).
- PX4 worlds: https://github.com/PX4/PX4-gazebo-models (BSD-3-Clause), SDF 1.9. `walls.sdf` is four walls 15 m tall (8 box tags); `forest.sdf` is Fuel tree models. Too simple.
- gz-sim bundled examples: https://github.com/gazebosim/gz-sim/tree/gz-sim8/examples/worlds — the visible part of the listing is feature demos; nothing navigation-style seen (listing was truncated).

### 3.11 DARPA SubT virtual worlds

- URLs: https://github.com/osrf/subt ; Fuel collection "SubT Tech Repo" (https://fuel.gazebosim.org/1.0/OpenRobotics/collections/SubT%20Tech%20Repo)
- Licence: repo LICENSE "Licensed under the Apache License, Version 2.0". Sampled Fuel model "Urban Starting Area": "Creative Commons Attribution 4.0 International".
- Format: tile-based mesh worlds for Ignition Gazebo. The catkin setup page installs `ros-melodic-desktop` and `ignition-dome`; the wiki also has a "Using Ignition Fortress" page.
- Size: "The SubT Tech Repo includes 65 worlds and 407 models"; "SubT environments ranged in size from an overall length of roughly 600m to over 6,000m".
- Related: https://github.com/LTU-RAI/darpa_subt_worlds (MIT; `.world` files with ROS 1 launch instructions; cave world 33 x 102 x 150 m; its README cites arXiv 2004.08452, which I did not open).
- Harmonic: a third-party project README (https://raw.githubusercontent.com/formiat/px4-ros2-drone-nav/main/README.md) says it is "Simulated in Gazebo Harmonic with PX4 SITL on the DARPA SubT Urban" Circuit Practice 01 world. Not tested by me.
- Fit: poor for a 20–30 m indoor study — huge, mesh-only, heavy to load; would need cropping and mesh rasterization.
- Sources: https://github.com/osrf/subt/wiki/Catkin-System-Setup ; https://github.com/osrf/subt/wiki/Tutorials ; https://www.openrobotics.org/blog/2022/2/3/subt-part-2-robots-and-environments

### 3.12 CMU autonomous exploration development environment

- URLs: https://www.cmu-exploration.com/development-environment ; https://github.com/HongbiaoZ/autonomous_exploration_development_environment
- Licence: no LICENSE file; `vehicle_simulator/package.xml` says `<license>BSD</license>`. The environment meshes are a separate ~500 MB download with no licence statement found.
- Environments: Campus (340 x 340 m), Indoor Corridors (130 x 100 m, "long and narrow corridors connected with lobby areas"), Multi-storage Garage (140 x 130 m, 5 floors), Tunnel Network (330 x 250 m), Forest (150 x 150 m). Each has a preview `pointcloud.ply`.
- Harmonic: branches include `humble`, `jazzy`, `lyrical`; the `jazzy` branch's package.xml depends on `ros_gz_sim` / `ros_gz_bridge` (the `humble` one depends on `gazebo_ros`).
- Conversion: crop a 20–30 m region, rasterize the point cloud or meshes.
- Paper: Cao et al., "Autonomous Exploration Development Environment and the Planning Algorithms" (https://arxiv.org/abs/2110.14573).

### 3.13 Height-field generators (direct 2.5D output)

- Isaac Lab terrains: https://github.com/isaac-sim/IsaacLab — LICENSE "SPDX-License-Identifier: BSD-3-Clause". Height-field functions in `source/isaaclab/isaaclab/terrains/height_field/hf_terrains.py`: random_uniform, pyramid_sloped, pyramid_stairs, discrete_obstacles, wave, stepping_stones. `discrete_obstacles_terrain` places random cuboids with configurable height range, width range and count and returns an int16 height field. Mesh terrains include random_grid, rails, pit, box, gap, repeated_objects.
- legged_gym: https://github.com/leggedrobotics/legged_gym — BSD 3-clause text (ETH Zurich / NVIDIA); its `terrain.py` imports `from isaacgym import terrain_utils`, so it depends on Isaac Gym. Paper link in README: https://arxiv.org/abs/2109.11978 .
- Use: planner-only maps with cm-level steps, stairs and low blocks. Not Gazebo worlds, not indoor layouts. Copy the numpy functions rather than installing the framework.

### 3.14 2.5D elevation-map datasets

- DLR "Benchmark Maps" (ARCHES, Mt. Etna): https://www.dlr.de/en/rm/research/publications-and-downloads/datasets/benchmark-maps — "published under the CC BY-SA 4.0 license"; 2.5D elevation maps plus traversability cost maps for path-planning benchmarking; outdoor planetary-analogue terrain; download behind a request form. Map count, size and format not stated on the pages read.
- Verti-Bench: repository README states "This project is released under the MIT license"; "100 elevation maps" from real off-road rock terrain, 1000 navigation tasks, built on Project Chrono (README at https://raw.githubusercontent.com/RobotiXX/Verti-Bench/HEAD/README.md ; the paper, arXiv 2502.11426, was not opened). Outdoor rock crawling, not indoor structure.
- ICRA 2026 LRC Arena point clouds (section 3.2c): the only indoor, structured, real elevation data found.
- I found no open dataset of indoor multi-room 2.5D height maps.

### 3.15 Seen but not pursued

- https://github.com/leonhartyao/gazebo_models_worlds_collection — GPL-3.0; models "collected from several public projects"; per-model licences not stated.
- https://github.com/open-rmf/rmf_demos — Apache-2.0; hotel, office, airport terminal, clinic, campus demos; README says tested on ROS 2 Kilted + Gazebo Ionic.
- https://github.com/boschresearch/pcg_gazebo — Apache-2.0 procedural world generation tool (only search-result level; targets old ROS / Gazebo 9).
- https://github.com/d1mitrios/aerial-explore-bench — MIT; ten seeded 20 x 20 m four-room worlds for a quadrotor and a wheeled robot in Isaac Sim; 0 stars; not hybrid locomotion.
- Multi-modal planning benchmarks that turned up in search (e.g. multi-robot multi-goal "multi-modal" planning) use "mode" in the task-and-motion sense, not locomotion modes.

---

## 4. Feature coverage against the wish list

| Wanted feature | Covered by |
|---|---|
| cm-level steps / thresholds | NIST arena elements (10 cm curb bars, 15 / 26.5 cm hurdles, ramps); Isaac Lab height fields. Nothing else. |
| Medium obstacles 0.1–1.5 m | World Collection SC7a / SC7b (1.2 m blocks), RP2 warehouse; TABV-style generator (0.8–1.25 m); NIST 1.2 m walls; AWS / Clearpath furniture (in meshes); TB4 maze 1 m walls |
| Tall, not flyable | NIST 2.4 m walls; World Collection (2.0 m walls, needs a rule or raising; 3–4 m in RP2 / forests); TB3 house 2.5 m walls |
| 1.2 m passages | World Collection SC2a, SC4, SC5, F2 doors, RP2; NIST arena lanes |
| Dead ends, long detours | World Collection SC3, SC8, F1 perfect mazes, F2 one-door offices; NIST mazes; MovingAI mazes / rooms |
| Multi-room / corridor / warehouse | World Collection F2, F3, RP1, RP2; HouseExpo; AWS; Clearpath |
| Disaster-arena style | NIST / RoboCup arenas |
| Many instances | BARN (300), MovingAI (hundreds), HouseExpo (35,126), generators (TABV-style, kr_param_map, World Collection families, Isaac Lab) |

---

## 5. Recommendations

(a) Full Gazebo runs on a handful of maps

1. World Collection worlds — SC2a (1.2 m corridor), SC3 (dead-end comb), SC7b (30 x 30 m clutter field with 1.2 m blocks), one F2 office (30 x 20 m), optionally RP2 warehouse (56 x 36 m, six height levels). Harmonic-native, primitives, Apache-2.0, start poses and difficulty descriptors included.
2. One NIST / RoboCup-Rescue-style arena rebuilt from a Hector `.raf` layout (for example `maze_10m_x_14m` or `exploration_eval_arena`) with 1.2 m walls, 2.4 m walls and the curb / hurdle elements. It is the only source with all three height classes and it carries a standard-test-method rationale.
3. One literature-comparable map: the TABV recipe (20 x 20 m, 80 pillars 0.8–1.2 m wide and 0.8–1.25 m tall, one 1 m barrier across the middle) written out as SDF boxes. This is the map family that the TABV, AGRNav and HE-Nav repositories ship, and the OMEGA paper describes the same layout.

Runner-up: AWS small warehouse via the EasyNav Harmonic port, if a realistic mesh world is wanted.

(b) Planner-only runs on many maps

1. TABV-style random-forest maps with seeds (protocol in the literature: 50–200 trials with varied obstacle placement), extended with your own low-step and tall-wall classes.
2. BARN's 300 worlds (difficulty-ordered, MIT in the challenge repo), upscaled and given heights by rule; and / or World Collection's seeded families (mazes, offices, aisles).
3. MovingAI mazes (`maze512-32` at 0.05 m per cell, or `maze512-16` at 0.075 m) and HouseExpo floor plans with a documented height-assignment rule, for large-N statistics on structured layouts. MovingAI room maps only after fixing the 1-cell doors.

Runner-up: kr_param_map (BSD-3, 30 x 30 x 3 m, dataset mode) and Isaac Lab discrete-obstacle height fields for the low-step class.

---

## 6. Not verified

- gz-sim Harmonic loading of any world: nothing was run. "Native" above means the files declare gz-sim / Harmonic or the README says so.
- Whether the Hector `ros2` branch targets gz-sim.
- Whether OMEGA's planner code is public (only the perception repo was found).
- The OneDrive "3D model" downloads mentioned in the AGRNav and HE-Nav READMEs (not opened).
- Physical sizes of the AWS hospital / small house / bookstore and the Clearpath office.
- Any Harmonic port of the AWS hospital or bookstore world.
- Licence of the CMU environment mesh archive; licence of the SPARC simulation assets; licence of the BARN ROS 2 repository and of the BARN generator repository (none stated).
- Whether kr_param_map obstacles vary in height.
- Which papers used World Collection (none found), the AWS worlds or the Clearpath worlds (not searched).
- The MIT flying-and-driving swarm paper's environment details (project page returned 403; only search-result text seen: "8 of our vehicles in a miniature town").
- SUNCG's current status as the basis of HouseExpo; HouseExpo door-opening widths (the data archive was not downloaded).
- Details of the second M4 thesis and the modal-switching paper (abstracts only).
- The simulator used in the hybrid-autonomy thesis at https://arxiv.org/html/2409.09967v1 (only the first part of the text was read; it is unnamed there).
- Obstacle heights actually used for the published tables in TABV / AGRNav / HE-Nav / OMEGA (the papers do not state them; only the released defaults were read).
- The AWS bookstore world's contents (the file listing could not be fetched).
- GitHub licence fields come from the public repository metadata and LICENSE / package.xml files; I did not audit third-party assets inside each repository.

