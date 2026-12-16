cmake_minimum_required(VERSION 3.16)
project(shm_tf_client)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)
set(dependencies builtin_interfaces geometry_msgs rclcpp tf2 tf2_ros shm_tf_interfaces)
foreach(dependency IN LISTS dependencies)
  find_package(${dependency} REQUIRED)
endforeach()

# Keep the client portable and avoid requiring a Windows DLL for the wrapper.
add_library(shm_tf_client STATIC src/buffer_client.cpp)
set_target_properties(shm_tf_client PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_compile_features(shm_tf_client PUBLIC cxx_std_17)
target_include_directories(shm_tf_client PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:include/${PROJECT_NAME}>")
target_link_libraries(shm_tf_client PUBLIC rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros
  ${geometry_msgs_TARGETS} ${builtin_interfaces_TARGETS} ${shm_tf_interfaces_TARGETS})
if(rclcpp_VERSION VERSION_LESS "28")
  target_compile_definitions(shm_tf_client PRIVATE SHM_TF_LEGACY_CLIENT_QOS)
endif()
ament_python_install_package(${PROJECT_NAME})
install(TARGETS shm_tf_client EXPORT export_shm_tf_client ARCHIVE DESTINATION lib)
install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
ament_export_targets(export_shm_tf_client)
ament_export_dependencies(${dependencies})
if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  ament_add_gtest(buffer_client_test test/buffer_client_test.cpp)
  target_link_libraries(buffer_client_test shm_tf_client)
  ament_add_pytest_test(python_client test/test_buffer_client.py
    ENV PYTHONDONTWRITEBYTECODE=1)
endif()
ament_package()
