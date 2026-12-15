^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_controllers
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``tf2_shm`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add ``ros2_control`` mobile base controller plugins that write odometry
  transforms directly to shared memory during the controller update.
* Keep the upstream controller configuration and make publication on
  ``/tf`` optional.
