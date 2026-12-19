^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_ros_py
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Populate ROS transform messages directly from pose values without
  allocating temporary NumPy arrays.
* Cancel pending ROS waits directly without scheduling an extra executor
  task on successful completion.
* Exercise mixed transform batches in the broadcaster test without
  renewing the graph owner's lease.

0.6.1 (2026-12-18)
------------------
* Run the composition smoke test with the multithreaded executor available
  on ROS 2 Rolling.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_ros_py`` to ``shm_tf_ros_py``.
* Import the ROS 2 Python API from ``shm_tf_ros_py`` or ``shm_tf.ros``.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Align the Python ROS wrapper version with the ``shm_tf`` 0.4.0 release.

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
* Expose the broadcaster and its modes through ``shm_tf.ros`` as well as
  ``shm_tf_ros_py``.

0.1.0 (2026-12-13)
------------------
* Provide a Python ROS wrapper for lookup, availability checks, velocity
  estimates, and stamped message transformations.
* Support asynchronous waits through rclpy or asyncio, and preserve the
  existing ``from shm_tf.ros import Buffer`` import.
