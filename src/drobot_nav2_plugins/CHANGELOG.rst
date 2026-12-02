^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package drobot_nav2_plugins
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-02)
------------------
* First public release.
* ``drobot_nav2_plugins::ModeAwareController``: outputs zero velocity during a flight segment and hands over to the
  inner controller on the ground. After landing it cuts the path so that it is followed from the landing spot.
* ``drobot_nav2_plugins::ModeAwareProgressChecker``: pauses the progress check during a flight segment and starts
  measuring again from the landing spot.
* ``FlightModeWatcher``: helper that subscribes to ``/mode_state`` and tells whether the robot is in a flight segment
  (also used by ``drobot_hybrid_planner``).
