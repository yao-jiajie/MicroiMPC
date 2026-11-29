cmake_minimum_required(VERSION 3.18)
project(c12b_dangerous_hardware LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(microi_mpc CONFIG REQUIRED)
set_target_properties(microi_mpc::microi_mpc_shared PROPERTIES
  IMPORTED_LOCATION_RELEASE "${VERIFIED_OVERLAY}/libmicroi_mpc.so"
  IMPORTED_LOCATION "${VERIFIED_OVERLAY}/libmicroi_mpc.so")
find_package(nlohmann_json CONFIG REQUIRED)
find_package(OpenSSL REQUIRED)
find_package(Threads REQUIRED)
add_executable(c12b_dangerous_hardware main.cpp)
target_include_directories(c12b_dangerous_hardware PRIVATE
  "${GENERATED_SUPPORT}" ../environment_bspline ../c12b_stop_regularization
  /home/yjj/distance-query-method-comparison/methods/method_05_bspline/native)
target_link_libraries(c12b_dangerous_hardware PRIVATE
  "${MICROI_MPC_VERIFIED_NATIVE}/libexperimental_bspline_provider.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_static.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_shua.a"
  microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json OpenSSL::Crypto Threads::Threads)
enable_testing()
add_executable(stop_checks ../c12b_dangerous_goals/hardware_gate_stop_checks.cpp)
target_include_directories(stop_checks PRIVATE "${GENERATED_SUPPORT}")
add_test(NAME dangerous_hardware_stop_checks COMMAND stop_checks)
add_executable(queue_clock_checks queue_clock_checks.cpp)
target_link_libraries(queue_clock_checks PRIVATE nlohmann_json::nlohmann_json)
add_test(NAME dangerous_queue_clock_checks COMMAND queue_clock_checks)
