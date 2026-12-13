^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.1.0 (2026-12-13)
------------------
* Provide a ROS-independent C++ reader and writer for shared transform
  histories on Linux.
* Store ordered transform samples in fixed-capacity rings with read-only client
  mappings, listener discovery, and futex-based notifications.
* Support interpolation, two-time lookups, velocity estimates, batch
  transformations, and process-local sharing of mappings and graph caches.
* Expose graph and pose change waits, shared-memory usage information, and an
  optional LTTng provider.
