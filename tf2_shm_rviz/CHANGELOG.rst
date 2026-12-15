^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_rviz
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``tf2_shm`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add adapted TF, RobotModel, and LaserScan displays that work with either
  RViz's stock TF transformer or Shared Memory TF.
* Preserve the stock controls and rendering, including motion compensation
  for laser scans. Label the adapted displays with a ``tf2_shm`` suffix in
  the Add Display dialog.
* Provide a starter configuration that loads all three displays with
  Shared Memory TF selected at startup.

0.3.0 (2026-12-13)
------------------
* Align the plugin package version with the ``tf2_shm`` 0.3.0 release
  and its registry ABI 2.

0.2.0 (2026-12-13)
------------------
* Align the plugin package version with the ``tf2_shm`` 0.2.0 release.

0.1.0 (2026-12-13)
------------------
* Add the Shared Memory TF transformer for RViz with frame discovery,
  transform lookups, and asynchronous waits for stamped messages.
* Provide a starter configuration for displaying a map with Shared Memory TF.
