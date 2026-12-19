^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_core
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Remove periodic graph owner renewal and expiry checks from readers
  and producers. After a crash, committed history can remain readable
  until the owner restarts. Check timestamps when freshness matters.
* Upgrade owners, readers and producers together for registry ABI 3.
  Remove calls to ``GraphWriter::heartbeat()`` and references to
  ``WriterOptions::liveness_lease``.
  Use ``WriterOptions::direct_drain_timeout`` to bound direct writes
  during a clock reset.
* Reuse frame ID hints for repeated named lookups and determine the
  latest common time before composing transforms on cached paths.
* Release completed async requests before the worker sleeps so the last
  completion can release its waiter.
* Reduce contention between lookup threads sharing a graph snapshot by
  distributing reference counts across 16 process-local reader slots.
* Avoid duplicate ring wakeups when a graph commit publishes a new
  or reparented transform.
* Check cached transform availability without composing poses. Use
  ``Buffer::transformStatus()`` to get the lookup status directly.
* Size batch search state by path length and wake each dynamic ring once
  during a graph reset.
* Release the producer's registry mapping after validation, reuse queue
  drain results and normalize queued poses once at the owner.

0.6.1 (2026-12-18)
------------------
* Fix false disconnected results from ``Buffer::prepare`` when connected
  frame pairs collide or exceed the automatic path cache capacity.
* Reduce graph refresh cost by sharing unchanged frame blocks and reusing
  cached paths when frames are appended.
* Skip redundant identity pose multiplications during transform lookups.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_core`` to ``shm_tf_core``.
* Update C++ includes to use ``shm_tf_core/`` and the namespace to
  ``shm_tf``. Rebuild applications against the renamed library.
* The default shared memory prefix changed from ``tf2_shm`` to ``shm_tf``.
  Upgrade the graph owner, readers and writers together so they discover
  the same history.

0.5.0 (2026-12-15)
------------------
* Add ``TransformWriter`` for producers that discover new child frames or
  change parents at runtime. Reserve child prefixes and submit static and
  dynamic transforms through bounded shared-memory queues.
* Start one worker per graph owner when queues are configured. Expose
  queue statistics, tracepoints and notifications for committed batches.
* Rebuild C++ consumers. The layouts of ``WriterOptions`` and ``GraphWriter``
  changed, and ``GraphWriter::stats()`` now returns a snapshot by value.
  The shared-memory registry layout is unchanged.

0.4.0 (2026-12-15)
------------------
* Add tracepoints for graph commits and direct ring writes. Distinguish
  individual sample writes from publication of a new graph revision.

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
