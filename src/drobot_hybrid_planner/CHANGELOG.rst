^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package drobot_hybrid_planner
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-02)
------------------
* First public release.
* ``drobot_hybrid_planner::HybridAStarPlanner``: a Nav2 global planner that plans driving and flying together in one
  search (grid A*, cost = wE x energy + wS x mode switches + wT x time).
* Locomotion ``modal`` (``rover_detour``, ``rover_climb``, ``hybrid``, ``drone_only``) and search ``objective``
  (``energy``, ``distance``), so that the methods can be compared with the same planner.
* Terrain classes and real heights are read from costmap layers (``terrain_layer``, ``height_layer``); the master cost is
  used for collision only.
* Flight constraints: clearance above obstacles, ceiling, length of one flight, body radius in flight, clearance at
  take-off and landing points, flying and landing only over cells of known height.
* Cost of driving over low steps (``energy_model.step_over``).
* Four energy sets: ``energy_params.yaml``, ``_derived``, ``_estimated_v0``, ``_estimated_v1`` (all estimates).
* Take-off and landing points are published on ``mode_switch_points`` (``drobot_msgs/ModeSwitchPlan``). During a flight
  the previous path is returned.
* The map and the searched area can be dumped to a file when a plan fails (``failure_dump_dir``).
* Example configuration listing every parameter the planner reads: ``config/hybrid_astar_params.yaml``.
