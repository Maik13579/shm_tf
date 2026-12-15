# SPDX-License-Identifier: Apache-2.0
cmake_minimum_required(VERSION 3.16)
project(tf2_shm_model VERSION 0.3.0 LANGUAGES CXX)

include(GNUInstallDirs)
include(CMakePackageConfigHelpers)
find_package(tf2_shm_core CONFIG REQUIRED)
option(TF2_SHM_MODEL_WITH_URDF "Read expanded URDF using urdfdom" ON)
option(TF2_SHM_MODEL_WITH_YAML "Read YAML using yaml-cpp" ON)
option(TF2_SHM_MODEL_WITH_JSON "Read JSON using nlohmann_json" ON)

add_library(tf2_shm_model SHARED src/model.cpp)
target_compile_features(tf2_shm_model PUBLIC cxx_std_17)
target_compile_options(tf2_shm_model PRIVATE -Wall -Wextra -Wpedantic)
target_link_libraries(tf2_shm_model PUBLIC tf2_shm_core::tf2_shm_core)
target_include_directories(tf2_shm_model PUBLIC
  "$<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>"
  "$<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>")
set_target_properties(tf2_shm_model PROPERTIES INSTALL_RPATH "$ORIGIN")

if(TF2_SHM_MODEL_WITH_URDF)
  find_package(urdfdom CONFIG REQUIRED)
  target_sources(tf2_shm_model PRIVATE src/urdf.cpp)
  target_link_libraries(tf2_shm_model PRIVATE urdfdom::urdfdom_model)
endif()
if(TF2_SHM_MODEL_WITH_YAML)
  find_package(yaml-cpp CONFIG REQUIRED)
  target_sources(tf2_shm_model PRIVATE src/yaml.cpp)
  if(TARGET yaml-cpp::yaml-cpp)
    target_link_libraries(tf2_shm_model PRIVATE yaml-cpp::yaml-cpp)
  else()
    target_link_libraries(tf2_shm_model PRIVATE yaml-cpp)
  endif()
endif()
if(TF2_SHM_MODEL_WITH_JSON)
  find_package(nlohmann_json CONFIG REQUIRED)
  target_sources(tf2_shm_model PRIVATE src/json.cpp)
  target_link_libraries(tf2_shm_model PRIVATE nlohmann_json::nlohmann_json)
endif()
foreach(format URDF YAML JSON)
  target_compile_definitions(tf2_shm_model PRIVATE
    TF2_SHM_MODEL_WITH_${format}=$<BOOL:${TF2_SHM_MODEL_WITH_${format}}>)
endforeach()

set(config_dir "${CMAKE_INSTALL_LIBDIR}/cmake/${PROJECT_NAME}")
install(TARGETS tf2_shm_model EXPORT tf2_shm_modelTargets LIBRARY DESTINATION "${CMAKE_INSTALL_LIBDIR}")
install(DIRECTORY include/ DESTINATION "${CMAKE_INSTALL_INCLUDEDIR}")
install(EXPORT tf2_shm_modelTargets NAMESPACE tf2_shm_model:: DESTINATION "${config_dir}")
configure_package_config_file(cmake/tf2_shm_modelConfig.cmake.in
  "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_modelConfig.cmake" INSTALL_DESTINATION "${config_dir}")
write_basic_package_version_file("${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_modelConfigVersion.cmake"
  COMPATIBILITY SameMinorVersion)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_modelConfig.cmake"
  "${CMAKE_CURRENT_BINARY_DIR}/tf2_shm_modelConfigVersion.cmake" DESTINATION "${config_dir}")

include(CTest)
if(BUILD_TESTING)
  find_package(GTest REQUIRED)
  add_executable(model_test test/model_test.cpp)
  target_link_libraries(model_test PRIVATE tf2_shm_model GTest::Main)
  target_compile_definitions(model_test PRIVATE
    MODEL_FIXTURES="${CMAKE_CURRENT_SOURCE_DIR}/test"
    EXPECT_URDF=$<BOOL:${TF2_SHM_MODEL_WITH_URDF}>
    EXPECT_YAML=$<BOOL:${TF2_SHM_MODEL_WITH_YAML}>
    EXPECT_JSON=$<BOOL:${TF2_SHM_MODEL_WITH_JSON}>)
  add_test(NAME model_test COMMAND model_test)
endif()
