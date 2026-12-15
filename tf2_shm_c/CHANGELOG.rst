^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_c
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

Forthcoming
-----------
* Add two-time and handle lookups, batched matrices and points, velocity,
  pose math, graph inspection, cancellation and pollable lookup requests.
* Expose per-child ring sizing, insertion details, writer and queue
  statistics, queue notifications and static model inspection and merging.
  Existing handle creation functions and option layouts remain compatible.

0.5.0 (2026-12-15)
------------------
* Add ``tf2_shm_writer_open_with_inputs`` to configure named queues alongside
  direct rings. Claim a queue, submit static and dynamic transforms singly
  or in mixed batches, and read per-queue statistics from the graph owner.

0.4.0 (2026-12-15)
------------------
* Add the optional ``tf2_shm_model`` handle in ``tf2_shm_c/model.h``.
  Load fixed transforms from files or strings, add poses in code and
  apply the combined model to a graph writer in one batch.

0.3.0 (2026-12-13)
------------------
* Add ``tf2_shm_writer_insert_batch()`` for static and dynamic writes,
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
