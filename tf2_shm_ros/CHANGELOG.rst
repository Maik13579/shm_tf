^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Load fixed transforms from ordered model files and expanded robot descriptions
  before starting the listener's subscriptions.
* Add ``CompatibleBuffer`` for shared-memory lookups through concrete TF2
  buffer types, including stock message filters and lifecycle callback groups.
* Add the read-only ``tf2_shm_lookup_provider`` component and executable with
  deferred transform lookup and availability services.
* Support two-time ``waitForTransform()`` calls through a fixed frame with one
  timeout and cancellation handle.
* Add ``distributed.launch.py`` to start the listener and native relay with
  direct ring reservations derived from one shared robot configuration.
* Trace the end of each listener TF message so the summary can match batched
  samples and discard rejected inputs at the message boundary.

0.3.0 (2026-12-13)
------------------
* Process each ``/tf`` or ``/tf_static`` message as one topology update.
  Existing rings continue to publish and notify per sample.
* Add ``TransformBroadcaster::sendTransformBatch()`` with a direct-write
  outcome per transform and one ROS message in hybrid modes.
* Use registry ABI 2. Deploy updated listeners and clients together.

0.2.0 (2026-12-13)
------------------
* Add the ``buffer.direct_writers`` listener parameter to reserve dynamic
  rings by child frame and fixed parent.
* Add a C++ ``TransformBroadcaster`` that can write directly to reserved
  rings and optionally mirror updates to ``/tf`` before or after the write.

0.1.0 (2026-12-13)
------------------
* Populate shared transform history from the ROS 2 dynamic and static TF
  topics.
* Provide a composable listener, diagnostics, configurable ring capacities and
  shared-memory limits, and simulation-clock reset handling.
* Expose the C++ TF2-compatible buffer with ROS time types, asynchronous waits,
  and MessageFilter support.
