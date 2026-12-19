^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_preload
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Run the broadcaster preload test without a custom graph owner lease.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_preload`` to ``shm_tf_preload``.
* Update library paths to ``libshm_tf_preload.so`` and
  ``libshm_tf_broadcaster_preload.so``. Use the ``SHM_TF_`` prefix for
  environment variables.
