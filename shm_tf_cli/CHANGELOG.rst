^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_cli
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Align the CLI version with the ``shm_tf`` 0.4.0 release.

0.3.0 (2026-12-13)
------------------
* Report the listener and client registry ABI versions in
  ``ros2 shm_tf doctor`` when they differ.
* Account for packed static pages once in the listener's shared-memory totals.

0.2.0 (2026-12-13)
------------------
* Include direct-writer control allocations in the shared-memory totals
  reported by ``ros2 shm_tf info``.

0.1.0 (2026-12-13)
------------------
* Add the ``ros2 shm_tf`` command for transform lookups and inspection of
  frame chains, history, buffer memory, and active readers.
* Provide live pose and tree views, discovery diagnostics, and ring-capacity
  suggestions based on observed history.
