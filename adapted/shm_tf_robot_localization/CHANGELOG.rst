^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_robot_localization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_robot_localization`` to ``shm_tf_robot_localization``.
* Update launch files to load ``shm_tf_robot_localization::Ekf`` or
  ``shm_tf_robot_localization::Ukf``. The standalone executables remain
  ``ekf_node`` and ``ukf_node``.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add EKF and UKF components and executables that read shared transforms
  and write the filtered transform directly to a reserved ring.
* Support local and global filters with the existing ``robot_localization``
  configuration and ROS topics.
