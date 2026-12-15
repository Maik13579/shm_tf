^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_robot_localization
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.4.0 (2026-12-15)
------------------
* Add EKF and UKF components and executables that read shared transforms
  and write the filtered transform directly to a reserved ring.
* Support local and global filters with the existing ``robot_localization``
  configuration and ROS topics.
