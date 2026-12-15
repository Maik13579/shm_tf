# tf2_shm_interfaces

These read-only ROS 2 services are private to the
[lookup provider](../tf2_shm_client/README.md). Use the generated types
directly or use the C++ and Python `BufferClient` wrappers.

| Default service | Type | Result |
| --- | --- | --- |
| `/tf2_shm_lookup_provider/lookup_transform` | [LookupTransform](srv/LookupTransform.srv) | Source in the target frame |
| `/tf2_shm_lookup_provider/lookup_transform_full` | [LookupTransformFull](srv/LookupTransformFull.srv) | Two timestamps through a fixed frame |
| `/tf2_shm_lookup_provider/can_transform` | [CanTransform](srv/CanTransform.srv) | Availability |
| `/tf2_shm_lookup_provider/can_transform_full` | [CanTransformFull](srv/CanTransformFull.srv) | Two-time availability |

```bash
ros2 service call /tf2_shm_lookup_provider/lookup_transform \
  tf2_shm_interfaces/srv/LookupTransform \
  '{target_frame: map, source_frame: base_link, timeout: {sec: 1}}'
```

Use the result only when [BufferStatus](msg/BufferStatus.msg) reports
`status.code == BufferStatus.OK`. On failure the provider supplies a message
and leaves the transform at its default value or returns false. Time zero
means latest. The timeout is elapsed steady time, with zero for an immediate
check. A client timeout cannot cancel an outstanding ROS service request.
