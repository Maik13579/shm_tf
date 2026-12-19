^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_controllers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_controllers`` to ``shm_tf_controllers``.
* Update controller type names in YAML files to use the
  ``shm_tf_controllers/`` plugin prefix.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add ``ros2_control`` mobile base controller plugins that write odometry
  transforms directly to shared memory during the controller update.
* Keep the upstream controller configuration and make publication on
  ``/tf`` optional.
