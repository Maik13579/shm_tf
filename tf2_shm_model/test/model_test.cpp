// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0

#include <tuple>
#include <gtest/gtest.h>
#include <unistd.h>

#include "tf2_shm_model/model.hpp"
#include "tf2_shm_core/buffer.hpp"

namespace
{
using namespace tf2_shm;
const std::string fixtures = MODEL_FIXTURES "/";

WriterOptions options()
{
  WriterOptions result;
  result.max_frames = 16;
  result.shm_namespace = "model_" + std::to_string(getpid()) + "_" +
    std::to_string(monotonic_now_ns());
  return result;
}

TEST(Model, DispatchesOnlyEnabledFormats)
{
  EXPECT_EQ(Model::supports("URDF"), bool(EXPECT_URDF));
  EXPECT_EQ(Model::supports("yaml"), bool(EXPECT_YAML));
  EXPECT_EQ(Model::supports("YML"), bool(EXPECT_YAML));
  EXPECT_EQ(Model::supports("json"), bool(EXPECT_JSON));
  EXPECT_FALSE(Model::supports("xml"));
  EXPECT_THROW(Model::from_file("missing.yaml"), std::invalid_argument);
  EXPECT_THROW(Model::from_file("robot.xacro"), std::invalid_argument);
  EXPECT_THROW(Model::from_file("no_extension"), std::invalid_argument);
  std::vector<std::string> files, names;
  for (const auto & [path, name, enabled] : std::vector<std::tuple<std::string, std::string, bool>>{
      {"base.urdf", "tool", EXPECT_URDF}, {"mount.yaml", "mount", EXPECT_YAML},
      {"camera.yml", "camera", EXPECT_YAML}, {"optical.json", "optical", EXPECT_JSON}})
  {
    if (enabled) {
      files.push_back(fixtures + path);
      names.push_back("robot/" + name);
    } else {
      EXPECT_THROW(Model::from_file(fixtures + path), std::invalid_argument);
    }
  }
  auto model = Model::from_files(files, "robot/");
  ASSERT_EQ(model.transforms().size(), names.size());
  for (std::size_t i = 0; i < names.size(); ++i) {
    EXPECT_EQ(model.transforms()[i].child, names[i]);
    EXPECT_TRUE(model.transforms()[i].is_static);
  }
  if (files.empty()) {return;}
  files.push_back(files.front());
  EXPECT_EQ(Model::from_files(files).transforms().size(), names.size());
}

TEST(Model, ChecksNamesRotationsAndCombinedTopologyBeforePublishing)
{
  Model model;
  model.add("base", "a", {});
  Model other;
  other.add("a", "b", {});
  model.merge(other);
  model.merge(other);
  EXPECT_THROW(model.add("b", "a", {}), std::invalid_argument);
  EXPECT_EQ(model.transforms().front().parent, "base");
  EXPECT_THROW(model.add("b", "base", {}), std::invalid_argument);
  EXPECT_THROW(model.add("b", "b", {}), std::invalid_argument);
  EXPECT_THROW(model.add("b", "/invalid", {}), std::invalid_argument);
  EXPECT_THROW(model.add("b", std::string(frame_name_bytes, 'x'), {}), std::invalid_argument);
  Pose pose;
  pose.rotation.coeffs().setZero();
  EXPECT_THROW(model.add("b", "bad", pose), std::invalid_argument);
  ASSERT_EQ(model.transforms().size(), 2U);

  auto config = options();
  config.direct_writers["base"] = "b";
  GraphWriter writer(config);
  EXPECT_THROW(model.apply(writer), std::invalid_argument);
  Model conflict;
  conflict.add("map", "base", {});
  EXPECT_THROW(conflict.apply(writer), std::invalid_argument);
  EXPECT_EQ(writer.stats().received, 0U);
}

TEST(Model, ReplacesTheWholeEdgeAndPublishesOnlyTheWinner)
{
  Model model;
  model.add("old", "camera", {});
  model.add("base", "lidar", {});
  Model patch;
  Pose offset;
  offset.translation.x() = 0.25;
  patch.add("base", "camera", offset);
  model.merge(patch);
  ASSERT_EQ(model.transforms().size(), 2U);
  EXPECT_EQ(model.transforms()[0].parent, "base");
  EXPECT_EQ(model.transforms()[1].child, "lidar");

  const auto config = options();
  GraphWriter writer(config);
  model.apply(writer);
  EXPECT_EQ(writer.stats().received, 2U);
  BufferOptions client;
  client.shm_namespace = config.shm_namespace;
  Buffer buffer(client);
  EXPECT_FALSE(buffer.getFrameId("old"));
  const auto pose = buffer.lookupTransform("base", "camera", 42);
  ASSERT_EQ(pose.status, Status::ok);
  EXPECT_DOUBLE_EQ(pose.pose.translation.x(), 0.25);
}

#if EXPECT_URDF && EXPECT_YAML
TEST(Model, CalibrationFileOverridesUrdfInListOrder)
{
  const auto urdf = fixtures + "base.urdf";
  const auto patch = fixtures + "calibration.yaml";
  const auto calibrated = Model::from_files({urdf, patch}, "r/");
  ASSERT_EQ(calibrated.transforms().size(), 1U);
  const auto & edge = calibrated.transforms().front();
  EXPECT_EQ(edge.child, "r/tool");
  EXPECT_EQ(edge.parent, "r/arm");
  EXPECT_DOUBLE_EQ(edge.pose.translation.x(), 1.25);
  EXPECT_TRUE(edge.pose.rotation.isApprox(Eigen::Quaterniond::Identity()));
  const auto reversed = Model::from_files({patch, urdf}, "r/");
  ASSERT_EQ(reversed.transforms().size(), 1U);
  EXPECT_DOUBLE_EQ(reversed.transforms().front().pose.translation.x(), 1);
}
#endif

TEST(Model, SharesOneRevisionAndAcceptsRepeatedStaticMessages)
{
  auto config = options();
  GraphWriter writer(config);
  Model model;
  model.add("base", "tool", {});
  model.add("tool", "camera", {});
  const auto revision = writer.graph().revision;
  model.apply(writer);
  EXPECT_EQ(writer.graph().revision, revision + 2);
  model.apply(writer);
  EXPECT_EQ(writer.insert("tool", "camera", 42, {}, true).status, InsertStatus::duplicate);
  EXPECT_EQ(writer.stats().duplicates, 3U);
  EXPECT_EQ(writer.graph().revision, revision + 2);
  EXPECT_EQ(writer.stats().static_frames, 2U);
  auto small = options();
  small.max_frames = 2;
  GraphWriter limited(small);
  EXPECT_THROW(model.apply(limited), ModelWriteError);
}

TEST(Model, RejectsInvalidInput)
{
  for (const auto * format : {"json", "yaml"}) {
    if (!Model::supports(format)) {continue;}
    for (const auto * entry : {
        R"({"parent":"base"})",
        R"({"parent":"base","child":"a","xyz":[1,2]})",
        R"({"parent":"base","child":"a","orientation":[0,1]})",
        R"({"parent":"base","child":"a","orientation":[0,0,0],"rpy":[0,0,0]})",
        R"({"parent":"base","child":"a","rpy":[0,0,0],"quaternion":[0,0,0,1]})",
        R"({"parent":"base","child":"a","quaternion":[0,0,0,0]})",
        R"({"parent":"base","child":"a","child":"b"})",
        R"({"parent":"base","child":"a","xzy":[0,0,0]})",
        R"({"parent":"base","child":""})"})
    {
      const auto text = std::string("{\"static_transforms\":[") + entry + "]}";
      EXPECT_THROW(Model::from_string(text, format, "prefix/"), std::invalid_argument) << text;
    }
    const auto patched = Model::from_string(
      R"({"static_transforms":[{"parent":"old","child":"a"},{"parent":"new","child":"a"}]})",
      format);
    ASSERT_EQ(patched.transforms().size(), 1U);
    EXPECT_EQ(patched.transforms().front().parent, "new");
    EXPECT_THROW(Model::from_string("{}", format), std::invalid_argument);
    EXPECT_THROW(Model::from_string("@", format), std::invalid_argument);
    const auto model = Model::from_string(
      R"({"static_transforms":[{"parent":"base","child":"a","rpy":[0,0,1.5707963267948966]}]})",
      format);
    EXPECT_TRUE((model.transforms().at(0).pose.rotation * Eigen::Vector3d::UnitX())
      .isApprox(Eigen::Vector3d::UnitY()));
    const auto xyzw = Model::from_string(
      R"({"static_transforms":[{"parent":"base","child":"b","orientation":[0,0,1,0]}]})",
      format);
    EXPECT_TRUE((xyzw.transforms().at(0).pose.rotation * Eigen::Vector3d::UnitX())
      .isApprox(-Eigen::Vector3d::UnitX()));
  }
  if (EXPECT_URDF) {EXPECT_THROW(Model::from_string("<robot/>", "urdf"), std::invalid_argument);}
}

#if EXPECT_URDF && EXPECT_YAML && EXPECT_JSON
TEST(Model, PreservesFixedDescendantsOfMovingJointsAcrossFormats)
{
  auto model = Model::from_files({fixtures + "base.urdf", fixtures + "mount.yaml",
      fixtures + "camera.yml", fixtures + "optical.json"}, "r/");
  const auto config = options();
  GraphWriter writer(config);
  model.apply(writer);
  BufferOptions client;
  client.shm_namespace = config.shm_namespace;
  Buffer buffer(client);
  EXPECT_FALSE(buffer.getFrameId("r/base"));
  writer.reset();
  auto result = buffer.lookupTransform("r/arm", "r/optical", 123);
  ASSERT_EQ(result.status, Status::ok);
  EXPECT_TRUE(result.pose.translation.isApprox(Eigen::Vector3d(-6, 2, 0)));
  ASSERT_EQ(writer.insert("r/base", "r/arm", 123, {}).status, InsertStatus::accepted);
  EXPECT_EQ(buffer.lookupTransform("r/base", "r/optical", 123).status, Status::ok);
}
#endif
}  // namespace
