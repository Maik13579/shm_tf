^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_interfaces
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Align the package version with the ``shm_tf`` 0.7.0 release.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_interfaces`` to ``shm_tf_interfaces``.
* Update service and message types to use ``shm_tf_interfaces``. Rebuild
  clients and providers together to use the same ROS 2 types.

0.5.0 (2026-12-15)
------------------
* Align the package version with the ``shm_tf`` 0.5.0 release.

0.4.0 (2026-12-15)
------------------
* Define ``LookupTransform``, ``LookupTransformFull``, ``CanTransform`` and
  ``CanTransformFull`` services for the read-only lookup provider.
* Report the outcome of each request with a shared ``BufferStatus`` message.
