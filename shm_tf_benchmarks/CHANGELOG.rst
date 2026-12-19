^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_benchmarks
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Refresh the published lookup, contention, scaling and deferred
  callback measurements.
* Remove graph owner heartbeat calls from the system and queued writer
  benchmarks. The microbenchmarks and contention tests no longer need
  extended owner leases.

0.6.1 (2026-12-18)
------------------
* Refresh the published lookup, client scaling and asynchronous wait
  measurements.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_benchmarks`` to ``shm_tf_benchmarks``.
* Update benchmark commands to use the ``shm_tf_`` executable prefix.
