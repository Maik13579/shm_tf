# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(shm_tf_model VERSION 0.6.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(shm_tf_core CONFIG REQUIRED)
option(SHM_TF_MODEL_WITH_URDF "Read expanded URDF using urdfdom" ON)
option(SHM_TF_MODEL_WITH_YAML "Read YAML using yaml-cpp" ON)
option(SHM_TF_MODEL_WITH_JSON "Read JSON using nlohmann_json" ON)

add_library(shm_tf_model SHARED src/model.cpp)
target_compile_features(shm_tf_model PUBLIC cxx_std_17)
target_compile_options(shm_tf_model PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(shm_tf_model PUBLIC shm_tf_core::shm_tf_core)
target_include_directories(shm_tf_model PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
set_target_properties(shm_tf_model PROPERTIES INSTALL_RPATH "$ORIGIN")

if(SHM_TF_MODEL_WITH_URDF)
  find_package(urdfdom CONFIG REQUIRED)
  target_sources(shm_tf_model PRIVATE src/urdf.cpp)
  target_link_libraries(shm_tf_model PRIVATE urdfdom::urdfdom_model)
endif()
if(SHM_TF_MODEL_WITH_YAML)
  find_package(yaml-cpp CONFIG REQUIRED)
  target_sources(shm_tf_model PRIVATE src/yaml.cpp)
  if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(shm_tf_model PRIVATE yaml-cpp::yaml-cpp)
  else()
    target_link_libraries(shm_tf_model PRIVATE yaml-cpp)
  endif()
endif()
if(SHM_TF_MODEL_WITH_JSON)
  find_package(nlohmann_json CONFIG REQUIRED)
  target_sources(shm_tf_model PRIVATE src/json.cpp)
  target_link_libraries(shm_tf_model PRIVATE nlohmann_json::nlohmann_json)
endif()
foreach(format URDF YAML JSON)
  target_compile_definitions(shm_tf_model PRIVATE
    SHM_TF_MODEL_WITH_${format}=$<BOOL:${SHM_TF_MODEL_WITH_${format}}>)
endforeach()

set(config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}")
install(TARGETS shm_tf_model EXPORT shm_tf_modelTargets LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(EXPORT shm_tf_modelTargets NAMESPACE shm_tf_model:: DESTINATION "${config_dir}")
configure_package_config_file(cmake/shm_tf_modelConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_modelConfig.cmake" INSTALL_DESTINATION "${config_dir}")
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/shm_tf_modelConfigVersion.cmake"
  COMPATIBILITY SameMinorVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_modelConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/shm_tf_modelConfigVersion.cmake" DESTINATION "${config_dir}")

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(model_test test/model_test.cpp)
  target_link_libraries(model_test PRIVATE shm_tf_model GTest::Main)
  target_compile_definitions(model_test PRIVATE
    MODEL_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/test"
    EXPECT_URDF=$<BOOL:${SHM_TF_MODEL_WITH_URDF}>
    EXPECT_YAML=$<BOOL:${SHM_TF_MODEL_WITH_YAML}>
    EXPECT_JSON=$<BOOL:${SHM_TF_MODEL_WITH_JSON}>)
  add_test(NAME model_test COMMAND model_test)
endif()
