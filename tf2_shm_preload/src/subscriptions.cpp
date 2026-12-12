// Copyright 2026 Maik Knof
// SPDX-License-Identifier: Apache-2.0
// Maintainer: Maik Knof

/// \file
/// \brief Move stock TF subscriptions to hidden topics at creation time.

#include <dlfcn.h>
#include <rcl/error_handling.h>
#include <rcl/subscription.h>
#include <rosidl_typesupport_cpp/message_type_support.hpp>
#include <tf2_msgs/msg/tf_message.hpp>

#include <string_view>

extern "C" rcl_ret_t rcl_subscription_init(rcl_subscription_t * subscription,
  const rcl_node_t * node, const rosidl_message_type_support_t * type_support,
  const char * topic_name, const rcl_subscription_options_t * options)
{
  using Init = decltype(&rcl_subscription_init);
  static const auto real = reinterpret_cast<Init>(dlsym(RTLD_NEXT, "rcl_subscription_init"));
  if (!real) {
    RCL_SET_ERROR_MSG("tf2_shm_preload could not resolve the original rcl_subscription_init");
    return RCL_RET_ERROR;
  }
  if (topic_name) {
    const std::string_view name(topic_name);
    // Limit this to standard TF names and TFMessage subscriptions. Performing
    // the substitution at rcl also feeds the resolved name to rclcpp's IPC
    // manager. The leading underscore hides the topics from default ROS lists.
    if ((name == "/tf" || name == "tf" || name == "/tf_static" || name == "tf_static") &&
      type_support == rosidl_typesupport_cpp::get_message_type_support_handle<tf2_msgs::msg::TFMessage>())
    {
      topic_name = (name == "/tf" || name == "tf") ?
        "/_disabled/tf" : "/_disabled/tf_static";
    }
  }
  return real(subscription, node, type_support, topic_name, options);
}
