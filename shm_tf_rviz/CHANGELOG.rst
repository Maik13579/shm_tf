^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_rviz
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Build the robot model display with ``urdf/model.hpp`` on ROS 2 Rolling
  and retain support for distributions that provide only ``urdf/model.h``.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_rviz`` to ``shm_tf_rviz``.
* Update the transformer and display class IDs in saved RViz
  configurations. Use the ``shm_tf_rviz/`` prefix and change the display
  name suffix from ``(tf2_shm)`` to ``(shm_tf)``.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add adapted TF, RobotModel, and LaserScan displays that work with either
  RViz's stock TF transformer or Shared Memory TF.
* Preserve the stock controls and rendering, including motion compensation
  for laser scans. Label the adapted displays with a ``shm_tf`` suffix in
  the Add Display dialog.
* Provide a starter configuration that loads all three displays with
  Shared Memory TF selected at startup.

0.3.0 (2026-12-13)
------------------
* Align the plugin package version with the ``shm_tf`` 0.3.0 release
  and its registry ABI 2.

0.2.0 (2026-12-13)
------------------
* Align the plugin package version with the ``shm_tf`` 0.2.0 release.

0.1.0 (2026-12-13)
------------------
* Add the Shared Memory TF transformer for RViz with frame discovery,
  transform lookups, and asynchronous waits for stamped messages.
* Provide a starter configuration for displaying a map with Shared Memory TF.
