^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package drobot_costmap_2_5d
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-02)
------------------
* First public release.
* ``drobot_costmap_2_5d::ElevationLayer``: a costmap layer that collects a height per cell from a camera point cloud, a
  LiDAR scan and an optional prior height map, and assigns one of four classes (free, rover-traversable, fly-over,
  impassable).
* ``drobot_costmap_2_5d::ElevationHeightLayer``: a layer that keeps the real heights (1 cm steps) in a grid of its own,
  read by the planner to choose the flight altitude.
* ``scan_range_bias`` node: republishes the LiDAR scan with 1 cm added to every range, so that a face lying on a cell
  boundary does not become one cell thicker.
* Sensor data is filtered by range (``max_sensor_range``), by body tilt (``level_gate``), by rover pose for camera points
  (``rover_pose``) and for heights cut off by the edge of the camera view (``confident_flyover_max``).
* Short steps are not treated as slopes (``traversability.step_span``).
* Example configuration listing every parameter the layer reads: ``config/elevation_params.yaml``.
