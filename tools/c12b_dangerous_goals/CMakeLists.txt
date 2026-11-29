cmake_minimum_required(VERSION 3.18)
project(microi_mpc_c12b_dangerous_goals LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(microi_mpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Threads REQUIRED)
if(NOT IS_DIRECTORY "${MICROI_MPC_VERIFIED_NATIVE}")
    message(FATAL_ERROR "Provide the matching verified provider build directory")
endif()
add_executable(c12b_dangerous_goals main.cpp)
target_include_directories(c12b_dangerous_goals PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline"
    "/home/yjj/distance-query-method-comparison/methods/method_05_bspline/native")
target_link_libraries(c12b_dangerous_goals PRIVATE
    "${MICROI_MPC_VERIFIED_NATIVE}/libexperimental_bspline_provider.a"
    "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_static.a"
    "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_shua.a"
    microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json Threads::Threads)
enable_testing()
add_executable(safe_stop_checks safe_stop_checks.cpp)
add_test(NAME c12b_safe_stop_checks COMMAND safe_stop_checks)
add_executable(nearest_safe_stop_checks nearest_safe_stop_checks.cpp)
target_link_libraries(nearest_safe_stop_checks PRIVATE microi_mpc::microi_mpc_shared)
add_test(NAME c12b_nearest_safe_stop_checks COMMAND nearest_safe_stop_checks)
