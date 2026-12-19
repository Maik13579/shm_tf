^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_ros
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Share one executor timer across up to 32 ready transform callbacks in
  mutually exclusive groups. Reentrant groups and custom timers retain
  independent callback delivery.
* Use the core availability check for ``canTransform()`` and collect
  listener diagnostics in one pass over frame statistics.
* Remove the listener's periodic graph heartbeat timer. After a listener
  crash, readers can still access committed transforms. Check timestamps
  when freshness matters.

0.6.1 (2026-12-18)
------------------
* Keep the five-argument transformability callback available with TF2 0.47.
  Use ``Buffer::TransformableResult`` to check the result across distributions.
* Keep composed listeners multithreaded on ROS 2 Rolling when
  ``component_container_mt`` is unavailable.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_ros`` to ``shm_tf_ros``.
* Update launch files and parameter files to use ``shm_tf_listener`` and
  ``shm_tf_lookup_provider``. The listener still reads ``/tf`` and
  ``/tf_static``.
* Update C++ includes and component names to use ``shm_tf_ros`` and
  rebuild dependent packages.

0.5.0 (2026-12-15)
------------------
* Configure named input queues with ``buffer.transform_writers``. Report
  per-queue diagnostics and ignore child frames reserved by prefix on
  both ``/tf`` and ``/tf_static``.
* Derive local producer queues and the relay import queue from the shared
  robot configuration in ``distributed.launch.py``.

0.4.0 (2026-12-15)
------------------
* Load fixed transforms from ``model.files`` and ``robot_description``
  before the listener subscribes to TF. Later definitions override earlier
  ones for the same child frame.
* Add ``CompatibleBuffer`` for libraries that accept a ``tf2_ros::Buffer``.
  Support stock message filters and callback groups on lifecycle nodes.
* Support two-time ``waitForTransform()`` calls through a fixed frame with
  one deadline and cancellation handle.
* Add the read-only ``shm_tf_lookup_provider`` component and executable.
  Defer lookup and availability responses while keeping the executor free
  to handle other requests.
* Add ``distributed.launch.py`` to start the listener and native relay with
  direct ring reservations derived from a shared robot configuration.
* Trace the end of each listener TF message so the trace summary can match
  batched samples and discard rejected inputs at the message boundary.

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
