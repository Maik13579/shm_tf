^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_bridge`` to ``shm_tf_bridge``.
* Use the ``shm_tf_bridge::`` prefix for component names and link C++
  writers against ``shm_tf_bridge::writer``.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add a C++ writer and seven ROS 2 components that write odometry, poses
  and transforms directly to reserved shared-memory rings.
* Support individual messages and batches without republishing on ``/tf``.
