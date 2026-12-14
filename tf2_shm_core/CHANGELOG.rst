^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Trace graph commits and direct ring writes. Record ordinary sample writes
  separately from graph publication and match batched listener events in
  the trace summary.

0.3.0 (2026-12-13)
------------------
* Pack one-sample static transform rings into shared pages. A 4 KiB
  page holds 21 static rings, and readers share the mapping for that page.
* Import only new descriptors after append-only graph revisions and retain
  previously cached paths.
* Add ``GraphWriter::insert_batch()`` for ordered static and dynamic writes.
  Publish all accepted topology changes in one revision and report each
  insertion separately.
* Advance the shared-memory registry ABI to 2. Upgrade the listener,
  clients, and direct writers together, then restart them.
* Document the native C++ API under ``docs/api``.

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
