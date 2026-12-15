^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^
Changelog for package tf2_shm_relay
^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^^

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
