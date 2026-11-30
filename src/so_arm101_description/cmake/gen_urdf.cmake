# Generate the installable URDF from the unmodified upstream URDF (cmake -P script).
#   -DIN=<third_party/SO-ARM100/so101_new_calib.urdf>  -DOUT=<generated file>  -DSUMS=<SHA256SUMS>
# Changes: the mesh path prefix, the rotation of the gripper joint origin (cmake/gripper_zero_shift.cmake), and one XML
# comment line added after the XML declaration.
# Any unexpected input stops the build.
foreach(v IN ITEMS IN OUT SUMS)
  if(NOT DEFINED ${v})
    message(FATAL_ERROR "gen_urdf.cmake: -D${v}= is required")
  endif()
endforeach()

include("${CMAKE_CURRENT_LIST_DIR}/gripper_zero_shift.cmake")
set(ORIG_COMMIT "385e8d7c68e24945df6c60d9bd68837a4b7411ae")
set(FROM "filename=\"assets/")
set(TO "filename=\"package://so_arm101_description/meshes/")
set(EXPECTED_REFS 34)

# 1. the input must be the recorded file (sha256 in SHA256SUMS)
file(SHA256 "${IN}" actual)
file(STRINGS "${SUMS}" sums_lines)
set(expected "")
foreach(line IN LISTS sums_lines)
  if(line MATCHES "^([0-9a-f]+)  third_party/SO-ARM100/so101_new_calib\\.urdf$")
    set(expected "${CMAKE_MATCH_1}")
  endif()
endforeach()
if(expected STREQUAL "")
  message(FATAL_ERROR "gen_urdf.cmake: no entry for the URDF in ${SUMS}")
endif()
if(NOT actual STREQUAL expected)
  message(FATAL_ERROR "gen_urdf.cmake: sha256 of ${IN} is ${actual}, recorded ${expected}")
endif()

# 2. the number of references to replace
file(READ "${IN}" content)
string(REGEX MATCHALL "filename=\"assets/" refs "${content}")
list(LENGTH refs n_refs)
string(REGEX MATCHALL "assets" any_assets "${content}")
list(LENGTH any_assets n_any)
if(NOT n_refs EQUAL EXPECTED_REFS OR NOT n_any EQUAL EXPECTED_REFS)
  message(FATAL_ERROR "gen_urdf.cmake: expected ${EXPECTED_REFS} 'assets' references, found ${n_refs} (all 'assets': ${n_any})")
endif()

# 3. replace, add the source comment after the XML declaration
string(REPLACE "${FROM}" "${TO}" content "${content}")
# the gripper joint origin must be found exactly once
string(FIND "${content}" "${GRIPPER_ORIGIN_ORIG}" origin_pos)
string(REPLACE "${GRIPPER_ORIGIN_ORIG}" "" content_wo_origin "${content}")
string(LENGTH "${content}" len_with)
string(LENGTH "${content_wo_origin}" len_without)
string(LENGTH "${GRIPPER_ORIGIN_ORIG}" len_origin)
math(EXPR n_origin "(${len_with} - ${len_without}) / ${len_origin}")
if(origin_pos EQUAL -1 OR NOT n_origin EQUAL 1)
  message(FATAL_ERROR "gen_urdf.cmake: expected the gripper joint origin exactly once, found ${n_origin}: ${GRIPPER_ORIGIN_ORIG}")
endif()
string(REPLACE "${GRIPPER_ORIGIN_ORIG}" "${GRIPPER_ORIGIN_NEW}" content "${content}")
set(decl "<?xml version=\"1.0\" encoding=\"utf-8\"?>\n")
string(FIND "${content}" "${decl}" decl_pos)
if(NOT decl_pos EQUAL 0)
  message(FATAL_ERROR "gen_urdf.cmake: unexpected XML declaration in ${IN}")
endif()
set(comment "<!-- GENERATED at build time (cmake/gen_urdf.cmake) from third_party/SO-ARM100/so101_new_calib.urdf (TheRobotStudio/SO-ARM100 ${ORIG_COMMIT}, Apache-2.0, sha256 ${actual}). Changes: mesh filename prefix assets/ -> package://so_arm101_description/meshes/; gripper joint origin rotated by Rz(-${GRIPPER_ZERO_SHIFT_RAD}) so that q = 0 is the closed jaw (cmake/gripper_zero_shift.cmake) -->\n")
string(REPLACE "${decl}" "${decl}${comment}" content "${content}")

get_filename_component(out_dir "${OUT}" DIRECTORY)
file(MAKE_DIRECTORY "${out_dir}")
file(WRITE "${OUT}" "${content}")
message(STATUS "gen_urdf.cmake: wrote ${OUT} (${n_refs} mesh paths replaced)")
