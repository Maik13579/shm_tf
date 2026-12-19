^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_c
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Use the core availability check for ``shm_tf_can_transform()``.
* Remove ``shm_tf_writer_heartbeat()`` and replace
  ``shm_tf_writer_options.liveness_lease_ms`` with ``reserved``.
  Leave this field at zero and keep the writer open while serving the graph.

* Rebuild C clients against ``libshm_tf_c.so.0.7`` after removing calls
  to the graph writer heartbeat.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_c`` to ``shm_tf_c``.
* Include ``shm_tf_c/shm_tf.h``, use the ``shm_tf_`` function prefix and
  ``SHM_TF_`` constants, and relink against ``libshm_tf_c``.
* Add two-time and handle lookups, batched matrices and points, velocity,
  pose math, graph inspection, cancellation and pollable lookup requests.
* Expose per-child ring sizing, insertion details, writer and queue
  statistics, queue notifications and static model inspection and merging.
  The new functions preserve existing option layouts.

0.5.0 (2026-12-15)
------------------
* Add ``shm_tf_writer_open_with_inputs`` to configure named queues alongside
  direct rings. Claim a queue, submit static and dynamic transforms singly
  or in mixed batches, and read per-queue statistics from the graph owner.

0.4.0 (2026-12-15)
------------------
* Add the optional ``shm_tf_model`` handle in ``shm_tf_c/model.h``.
  Load fixed transforms from files or strings, add poses in code and
  apply the combined model to a graph writer in one batch.

0.3.0 (2026-12-13)
------------------
* Add ``shm_tf_writer_insert_batch()`` for static and dynamic writes,
  with one status per update and one revision for topology changes.
* Document the C functions, handle ownership, and status codes under
  ``docs/api``.

0.2.0 (2026-12-13)
------------------
* Allow a C graph writer to reserve fixed-parent edges at startup.
* Add an opaque ring writer handle for opening, updating, and releasing
  one reserved edge.

0.1.0 (2026-12-13)
------------------
* Expose the native buffer through a C header and a shared library, with opaque
  handles and status codes.
* Support timed pose lookups, transform insertion, writer heartbeats, and clock
  resets.
* Provide a standalone CMake target and an example that reads a transform from
  a Python writer.
