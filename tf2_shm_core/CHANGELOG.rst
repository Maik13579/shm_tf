^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.2.0 (2026-12-13)
------------------
* Reserve dynamic rings for configured fixed-parent edges at graph startup.
* Add ``DirectRingWriter`` so one producer per edge can append transforms
  in its own process and wake waiting readers.
* Coordinate direct writes with graph resets and account for their control
  data in shared-memory usage reports.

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
