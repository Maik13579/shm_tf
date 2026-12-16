^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_client
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
