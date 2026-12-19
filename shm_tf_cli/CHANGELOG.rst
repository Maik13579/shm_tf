^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_cli
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Report registry readability in ``ros2 shm_tf doctor``. A readable
  registry can outlive a crashed listener.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_cli`` to ``shm_tf_cli``.
* Run ``ros2 shm_tf`` instead of ``ros2 tf2_shm`` in shell commands and
  scripts.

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
