cmake_minimum_required(VERSION 3.18)
project(microi_mpc_c12b_first_goal LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
find_package(microi_mpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
if(NOT IS_DIRECTORY "${MICROI_MPC_VERIFIED_NATIVE}")
    message(FATAL_ERROR "Provide the verified provider build directory")
endif()
set(_shared "${CMAKE_CURRENT_SOURCE_DIR}/../environment_bspline")
add_executable(c12b_first_goal main.cpp)
target_include_directories(c12b_first_goal PRIVATE "${_shared}"
    "/home/yjj/distance-query-method-comparison/methods/method_05_bspline/native")
target_link_libraries(c12b_first_goal PRIVATE
    "${MICROI_MPC_VERIFIED_NATIVE}/libexperimental_bspline_provider.a"
    "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_static.a"
    "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_shua.a"
    microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json OpenSSL::Crypto Threads::Threads)
enable_testing()
add_executable(playout_checks playout_checks.cpp)
target_link_libraries(playout_checks PRIVATE microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json)
add_test(NAME c12b_playout_checks COMMAND playout_checks "${CMAKE_CURRENT_BINARY_DIR}/playout_check")
add_executable(acked_queue_checks acked_queue_checks.cpp)
add_test(NAME c12b_acked_queue_checks COMMAND acked_queue_checks)
