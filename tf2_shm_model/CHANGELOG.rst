^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_model
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.0 (2026-12-15)
------------------
* Load fixed transforms from URDF, YAML or JSON files or define them in
  C++ without ROS. Each file parser can be disabled independently at build
  time.
* Merge models in order and apply the result in one batch. Later files
  replace earlier definitions for the same child frame, so calibration
  files can override individual URDF joints.
