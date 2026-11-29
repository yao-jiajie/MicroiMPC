cmake_minimum_required(VERSION 3.18)
project(c12b_safe_goal_benchmark LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

find_package(microi_mpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Python3 REQUIRED COMPONENTS Interpreter)
find_package(Threads REQUIRED)
set_target_properties(microi_mpc::microi_mpc_shared PROPERTIES
  IMPORTED_LOCATION_RELEASE "${VERIFIED_OVERLAY}/libmicroi_mpc.so"
  IMPORTED_LOCATION "${VERIFIED_OVERLAY}/libmicroi_mpc.so")

set(geometry_sources "${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline")
set(fused_kernel "${CMAKE_CURRENT_BINARY_DIR}/bspline_fused_kernel.cpp")
set(row_geometry "${CMAKE_CURRENT_BINARY_DIR}/row_geometry")
set(row_files experimental_bspline_provider.cpp fused_bspline_query.cpp fused_bspline_query.h
  fused_bspline_finish.inc selection_buffer.h)
set(row_inputs ${row_files})
list(TRANSFORM row_inputs PREPEND "${geometry_sources}/")
list(TRANSFORM row_files PREPEND "${row_geometry}/")
set(build_manifest "${MICROI_MPC_VERIFIED_NATIVE}/build_inputs.json")
# Rebuild the provider and fused query together so their row storage layouts match.
add_custom_command(OUTPUT ${row_files}
  COMMAND "${Python3_EXECUTABLE}" "${CMAKE_CURRENT_SOURCE_DIR}/prepare_row_geometry.py"
          "${geometry_sources}" "${build_manifest}" "${row_geometry}"
  DEPENDS "${CMAKE_CURRENT_SOURCE_DIR}/prepare_row_geometry.py" "${build_manifest}" ${row_inputs}
  VERBATIM)
add_custom_command(OUTPUT "${fused_kernel}"
  COMMAND "${Python3_EXECUTABLE}" "${geometry_sources}/prepare_bspline_fused.py"
          "${BSPLINE_REFERENCE_HEADERS}/query.cpp" "${fused_kernel}"
  DEPENDS "${geometry_sources}/prepare_bspline_fused.py" "${BSPLINE_REFERENCE_HEADERS}/query.cpp"
  VERBATIM)

add_executable(c12b_safe_goal_benchmark main.cpp ${row_files} "${fused_kernel}")
target_compile_definitions(c12b_safe_goal_benchmark PRIVATE EIGEN_MPL2_ONLY)
option(MICROI_MPC_C12B_DEADLINE_OPTIMIZATION "Build with the offline deadline optimization overlay" OFF)
if(MICROI_MPC_C12B_DEADLINE_OPTIMIZATION)
  target_compile_definitions(c12b_safe_goal_benchmark PRIVATE MICROI_MPC_C12B_DEADLINE_OPTIMIZATION)
endif()
target_compile_options(c12b_safe_goal_benchmark PRIVATE -ffp-contract=off)
target_include_directories(c12b_safe_goal_benchmark PRIVATE "${row_geometry}" "${geometry_sources}"
  ../c12b_stop_regularization "${SEALED_SUPPORT}" "${BSPLINE_REFERENCE_HEADERS}"
  "${SHUA_ROOT}/include" "${SHUA_ROOT}/src")
target_link_libraries(c12b_safe_goal_benchmark PRIVATE
  "${MICROI_MPC_VERIFIED_NATIVE}/libexperimental_bspline_provider.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_static.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_shua.a"
  microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json Threads::Threads)
