# SPDX-License-Identifier: Apache-2.0

execute_process(
  COMMAND "${GENERATOR}" "${URDF}" --frame-prefix test/
  OUTPUT_VARIABLE output
  ERROR_VARIABLE error
  RESULT_VARIABLE result)
if(NOT result STREQUAL "0")
  message(FATAL_ERROR "generate_direct_writers failed: ${error}")
endif()

string(REGEX REPLACE " +#" " #" output "${output}")
foreach(entry IN ITEMS
    [=["test/finger": "test/arm" # joint grip (prismatic)]=]
    [=["test/wrist_yaw": "test/arm" # joint wrist_yaw_joint (continuous)]=]
    [=["test/wrist_pitch": "test/wrist_yaw" # joint wrist_pitch_joint (revolute)]=]
    [=["test/mirror": "test/arm" # joint mirrored_grip (prismatic), mimics grip]=]
    [=["test/tip": "test/mirror" # joint tip_grip (prismatic), mimics mirrored_grip]=]
    [=["test/counterweight": "test/wrist_pitch" # joint counterweight_joint (revolute), mimics wrist_roll_joint]=])
  string(FIND "${output}" "${entry}\n" location)
  if(location EQUAL -1)
    message(FATAL_ERROR "Missing inline entry: ${entry}\nOutput:\n${output}")
  endif()
endforeach()

foreach(child IN ITEMS sensor tool_tcp floating_platform)
  string(FIND "${output}" "\"test/${child}\":" location)
  if(NOT location EQUAL -1)
    message(FATAL_ERROR "Unexpected direct-writer reservation: ${child}")
  endif()
endforeach()
