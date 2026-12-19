^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_client
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Refresh the C++ and Python service client measurements.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_client`` to ``shm_tf_client``.
* Use ``shm_tf_client`` for C++ and Python clients. The default provider
  name is now ``shm_tf_lookup_provider``.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Add C++ and Python ``BufferClient`` APIs for nodes that cannot access
  the listener's shared memory. Query transforms and check availability
  through ROS 2 services.
* Support blocking and asynchronous lookups at one time or at two times
  through a fixed frame. Allow callers to cancel pending requests locally.
