^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add a C++ writer and seven ROS 2 components that write odometry, poses
  and transforms directly to reserved shared-memory rings.
* Support individual messages and batches without republishing on ``/tf``.
