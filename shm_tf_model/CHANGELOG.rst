^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_model
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_model`` to ``shm_tf_model``.
* Include ``shm_tf_model/model.hpp`` and use ``shm_tf::Model`` to load
  static transforms.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Load fixed transforms from URDF, YAML or JSON files or define them in
  C++ without ROS. Each file parser can be disabled independently at build
  time.
* Merge models in order and apply the result in one batch. Later files
  replace earlier definitions for the same child frame, so calibration
  files can override individual URDF joints.
