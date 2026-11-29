cmake_minimum_required(VERSION 3.18)
project(c12b_dangerous_layout LANGUAGES CXX)
set(CMAKE_CXX_STANDARD 17)
find_package(microi_mpc CONFIG REQUIRED)
find_package(nlohmann_json CONFIG REQUIRED)
find_package(Threads REQUIRED)
add_executable(inspect_layout main.cpp)
target_include_directories(inspect_layout PRIVATE ../environment_bspline
  /home/yjj/distance-query-method-comparison/methods/method_05_bspline/native)
target_link_libraries(inspect_layout PRIVATE
  "${MICROI_MPC_VERIFIED_NATIVE}/libexperimental_bspline_provider.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_static.a"
  "${MICROI_MPC_VERIFIED_NATIVE}/external_bspline/libbspline_shua.a"
  microi_mpc::microi_mpc_shared nlohmann_json::nlohmann_json Threads::Threads)
