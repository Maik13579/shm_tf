# Load static transforms

Use `tf2_shm_model` to define fixed mounts, sensor offsets and calibration
frames once at startup. The same loaders work in the ROS listener and in native
C++, C, Python and Rust applications. No extra process is needed.

## Load files with the native server

Add a top-level `model` section to the [server configuration](../tf2_shm_server/README.md#configuration).
Relative paths start at the directory containing the server YAML.

```yaml
model:
  files: [robot.urdf, calibration.yaml]
```

Files load in order. The final definition of a child wins. Enable the
[parsers](#build-without-ros) for each format you use. For an embedded
owner, see [C++](#c), [C](#c-api) or [Python](#python).

## Load files at listener startup

Save this example as `listener.yaml`. Set the paths to files on the machine
running the listener. Relative paths resolve from its working directory.

```yaml
tf2_shm_listener:
  ros__parameters:
    model:
      files:
        - /etc/robot/robot.urdf
        - /etc/robot/sensors.yaml
        - /etc/robot/tool.json
      frame_prefix: "robot/"
```

```bash
ros2 run tf2_shm_ros tf2_shm_listener --ros-args --params-file listener.yaml
```

The listener reads `model.files` **in list order** and selects a loader from
each file extension, ignoring case. Omit `model.files` to start without files.
**The last definition of each child frame wins.** Put a calibration file
after the base URDF to override selected mounts. Other children keep their
original transforms.

The optional `model.frame_prefix` is prepended literally to both names in each
loaded edge. Include the trailing slash if you want one. It leaves topic input
and direct-writer names unchanged.

You can also supply expanded URDF XML through the listener's
`robot_description` string parameter. The listener processes it after the
files with the same prefix, so its fixed joints take precedence over the
files. For a YAML patch to take precedence, put the URDF in `model.files`
before the patch and leave `robot_description` unset. Restart the listener
to reload the model.

## URDF

The `.urdf` loader reads each `fixed` joint's origin relative to its parent
link. It preserves fixed descendants of moving joints. For example, a camera
mounted on a moving arm keeps its fixed transform to the arm. A joint-state
publisher or a direct writer must still supply the moving edge.

Expand Xacro before loading. See the [small URDF example](../tf2_shm_model/test/base.urdf).

## YAML and JSON

Both formats use a `static_transforms` list. Each entry describes the pose of
the child in the parent frame. Save this example as `sensors.yaml` or `sensors.yml`.

```yaml
static_transforms:
  - parent: base_link
    child: lidar
    xyz: [0.4, 0.0, 0.3]
    orientation: [0, 0, 1.5707963267948966]
  - parent: base_link
    child: camera
    xyz: [0.2, 0.0, 0.8]
    orientation: [0, 0, 0, 1]
```

Here is a separate `tool.json` that adds another edge.

```json
{
  "static_transforms": [
    {
      "parent": "tool",
      "child": "probe",
      "xyz": [0.0, 0.0, 0.05],
      "orientation": [0, 0, 0]
    }
  ]
}
```

| Field | Meaning |
| --- | --- |
| `parent`, `child` | Required frame names without a leading slash. |
| `xyz` | Translation in metres. Defaults to zero. |
| `orientation` with 3 numbers | Roll, pitch, yaw in radians about fixed X, Y, Z axes. |
| `orientation` with 4 numbers | Unit quaternion in **X, Y, Z, W** order. |

Omitting the rotation gives the identity. You can use `rpy` or `quaternion`
instead of `orientation` to make the representation explicit. Specify at most
one rotation per edge. A JSON-only build needs no YAML parser and vice versa.

## Patch a URDF with a calibration file

For example, list `robot.urdf` first and `calibration.yaml` second in
the server configuration above or in the following ROS parameters.

```yaml
tf2_shm_listener:
  ros__parameters:
    model:
      files: ["/etc/robot/robot.urdf", "/etc/robot/calibration.yaml"]
```

If the URDF defines a fixed joint for `lidar`, this `calibration.yaml` replaces
it with the measured mount pose.

```yaml
static_transforms:
  - parent: base_link
    child: lidar
    xyz: [0.405, 0.002, 0.301]
    orientation: [0, 0, 1.5707963267948966]
```

The child name selects the edge. The new entry replaces the **entire**
parent and pose. Omitted translation defaults to zero and omitted rotation
defaults to identity. The same rule applies to repeated entries in a YAML or
JSON list, native model merges and programmatic additions. Only the final
transform for each child reaches the writer.

## Add a mount at runtime

A separate native process can use a [transform writer](transform-writers.md)
to add a static child below a model frame. For example, load `base → mount`
from a file and reserve the prefix `camera/` for a driver that sends
`mount → camera/optical`. The driver must resend its mount after the graph
owner restarts. A model file cannot define a child reserved for a writer.

## Conflicts and updates

- Invalid names, invalid poses, cycles, unknown extensions and disabled loaders
  still cause an error.
- The model cannot claim a dynamic child, including a direct-writer reservation.
  Applying a model checks for cycles through existing edges.
- The writer publishes topology changes in one batch. Storage failures such as
  a full registry can leave some samples inserted in a native writer. The ROS
  listener exits on startup failure.
- The listener still receives `/tf_static`. An identical static message is a
  duplicate even with a different timestamp. A different static pose can
  replace the loaded value. If Robot State Publisher broadcasts the original
  URDF mount after startup, it can undo a calibration patch. Keep that
  publisher in sync with the patch or disable its static output.
- Static transforms survive dynamic clock resets. The loader does no work
  during lookups.

## Build without ROS

[Install the C++ core](native/install.md#c-core) first. The model package uses plain
CMake. All three parsers default to `ON`. Each disabled parser skips both its
source file and dependency discovery.

| CMake switch | Required when enabled |
| --- | --- |
| `TF2_SHM_MODEL_WITH_URDF` | urdfdom |
| `TF2_SHM_MODEL_WITH_YAML` | yaml-cpp |
| `TF2_SHM_MODEL_WITH_JSON` | nlohmann_json |

For example, build only the YAML loader from the repository root.

```bash
prefix="$PWD/build/standalone/install"
cmake -S tf2_shm_model -B build/standalone/model \
  -DCMAKE_BUILD_TYPE=Release -DBUILD_TESTING=OFF \
  -DCMAKE_PREFIX_PATH="$prefix" -DCMAKE_INSTALL_PREFIX="$prefix" \
  -DCMAKE_INSTALL_LIBDIR=lib \
  -DTF2_SHM_MODEL_WITH_URDF=OFF \
  -DTF2_SHM_MODEL_WITH_YAML=ON \
  -DTF2_SHM_MODEL_WITH_JSON=OFF
cmake --build build/standalone/model --parallel
cmake --install build/standalone/model
```

All three switches can be `OFF` for programmatic models. Tests require GoogleTest.
For the [C library](native/install.md#c-library) or [Python bindings](native/install.md#native-python),
install the model first and add `-DTF2_SHM_WITH_MODEL=ON` to the binding's CMake
command. The ROS workspace build enables those bindings by default. Its package
manifests declare dependencies for the full build, so rosdep can still install
all parsers even when CMake disables one.

## C++

Link `tf2_shm_model::tf2_shm_model` after `find_package(tf2_shm_model CONFIG REQUIRED)`.
Use your existing graph writer. Keep it alive and refresh its heartbeat as in
the [native writer example](native/cpp.md).

```cpp
#include <tf2_shm_model/model.hpp>

void load_robot(tf2_shm::GraphWriter & writer)
{
  auto model = tf2_shm::Model::from_files({"robot.urdf", "sensors.yaml"}, "r/");
  model.merge(tf2_shm::Model::from_file("tool.json", "r/"));
  model.apply(writer);
}
```

`Model::supports("yaml")` checks the compiled formats. Use
`Model::from_string(text, "urdf", prefix)` for in-memory input. Use
`Model::add(parent, child, pose)` to define a fixed edge in code and
`transforms()` to inspect the ordered batch. Invalid input throws
`std::invalid_argument`. A rejected write raises `ModelWriteError` with the
insertion status.

## Python

```python
from tf2_shm_model import Model

def load_robot(writer):
    model = Model.from_files(["robot.urdf", "sensors.yaml"], frame_prefix="r/")
    model.add("r/camera", "r/lens", (0, 0, 0.02), (0, 0, 0, 1))
    model.apply(writer)
```

Pass a live [GraphWriter](native/python.md). Use `Model.supports("json")`,
`Model.from_file(path)`, `Model.from_string(text, format)`, `model.merge(other)`,
`len(model)` and `model.transforms` to build and inspect the model.
Programmatic `add` takes an XYZW quaternion. Invalid input raises `ValueError`.

## C API

Include [model.h](../tf2_shm_c/include/tf2_shm_c/model.h) and link
`tf2_shm_c::tf2_shm_c`. Later load calls override earlier definitions by child. A failed parse or merge
leaves the model unchanged. Destroying a model leaves the applied poses in
the writer.

```c
#include <tf2_shm_c/model.h>

tf2_shm_status load_robot(tf2_shm_writer *writer)
{
  tf2_shm_model *model = NULL;
  tf2_shm_status rc = tf2_shm_model_create(&model);
  if (rc == TF2_SHM_OK) {
    rc = tf2_shm_model_load_file(model, "robot.urdf", "r/");
  }
  if (rc == TF2_SHM_OK) {
    rc = tf2_shm_model_load_file(model, "sensors.yaml", "r/");
  }
  if (rc == TF2_SHM_OK) {
    rc = tf2_shm_model_apply(model, writer);
  }
  tf2_shm_model_destroy(model);
  return rc;
}
```

`tf2_shm_model_supports(format)` checks availability.
`tf2_shm_model_load_string(model, text, format, prefix)` accepts in-memory
input. Use `tf2_shm_model_add(model, parent, child, &pose)` for a fixed pose.
Pass `NULL` for an empty prefix.

## Rust

Build the [C library](native/install.md#c-library) with
`-DTF2_SHM_WITH_MODEL=ON` and enable the Rust crate's `model` feature.
The C library determines which file formats are available.
With a mutable `GraphWriter` named `owner`, load the base description first
and override individual mounts from a second file.

```rust
let mut model = tf2_shm::Model::new()?;
model.load_file("robot.urdf", "")?;
model.load_file("calibration.yaml", "")?;
model.apply(&mut owner)?;
```

See the [Rust model API](api/rust.md#static-models) for inspecting the result.
