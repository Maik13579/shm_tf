^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_gz_bridge
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_gz_bridge`` to ``shm_tf_gz_bridge``.
* Launch the ``shm_tf_gz_bridge`` executable or load the
  ``shm_tf_gz_bridge::GzBridge`` component.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add a ROS 2 component that writes dynamic transforms from a Gazebo
  Transport ``gz.msgs.Pose_V`` topic to reserved rings. Optionally publish
  the same batch on ``/tf``.
