^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package shm_tf_relay
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

0.7.0 (2026-12-19)
------------------
* Remove graph owner lease settings from relay tests and benchmarks.
  Idle TCP peers still exchange heartbeats.

0.6.1 (2026-12-18)
------------------
* Align the package version with the ``shm_tf`` 0.6.1 release.

0.6.0 (2026-12-16)
------------------
* Rename ``tf2_shm_relay`` to ``shm_tf_relay``.
* Update startup scripts to run ``shm_tf_relay`` and match the local
  graph owner's shared memory prefix on each host.

0.5.0 (2026-12-15)
------------------
* Relay dynamically discovered child frames by prefix. Preserve each
  sample's parent when a child changes parents. On reconnect, send the
  latest available sample for each child and resume live updates.
* Keep the existing wire format for fixed edges alone. Upgrade all peers
  before enabling dynamic exports.

0.4.0 (2026-12-15)
------------------
* Relay preconfigured dynamic transforms with fixed parents over TCP
  between computers on one robot. Send the latest sample on connection
  and forward new samples without replaying the full history.
* Pause an export independently if its parent or transform type changes.
  Report rejected imports per edge.
* Add ``--print-reservations`` to derive a host's direct writer reservations
  from the shared robot configuration.
