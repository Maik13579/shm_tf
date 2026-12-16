^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_gz_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add a ROS 2 component that writes dynamic transforms from a Gazebo
  Transport ``gz.msgs.Pose_V`` topic to reserved rings. Optionally publish
  the same batch on ``/tf``.
