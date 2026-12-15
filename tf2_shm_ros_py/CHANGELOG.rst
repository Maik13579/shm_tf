^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_ros_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``tf2_shm`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Align the Python ROS wrapper version with the ``tf2_shm`` 0.4.0 release.

0.3.0 (2026-12-13)
------------------
* Add ``TransformBroadcaster.sendTransformBatch()`` with a per-transform
  direct-write result and optional publication of the original batch on
  ``/tf``.
* Document buffer lookups, asynchronous waits, and broadcasting under
  ``docs/api``.

0.2.0 (2026-12-13)
------------------
* Add a Python ``TransformBroadcaster`` with direct writes and optional
  ``/tf`` mirroring.
* Expose the broadcaster and its modes through ``tf2_shm.ros`` as well as
  ``tf2_shm_ros_py``.

0.1.0 (2026-12-13)
------------------
* Provide a Python ROS wrapper for lookup, availability checks, velocity
  estimates, and stamped message transformations.
* Support asynchronous waits through rclpy or asyncio, and preserve the
  existing ``from tf2_shm.ros import Buffer`` import.
