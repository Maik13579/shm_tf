# tf2_shm_model

Load fixed transforms from URDF, YAML or JSON into an existing graph writer.
The last definition of each child wins, so a calibration file can override
selected joints from an earlier URDF. The library works without ROS. Each file parser can be disabled independently.

```cpp
#include <tf2_shm_model/model.hpp>

tf2_shm::GraphWriter writer;
auto model = tf2_shm::Model::from_files({"robot.urdf", "sensors.yaml"});
model.apply(writer);
```

[Loader guide](../docs/model-loaders.md) · [Standalone build](../docs/model-loaders.md#build-without-ros) · [ROS listener](../docs/model-loaders.md#load-files-at-listener-startup)
