# Builds the replication demo against the installed towr package (README "Use" section).
cmake_minimum_required(VERSION 3.1.0)
project(towr_replication_demo CXX)
find_package(towr 1.2 REQUIRED)
find_package(ifopt REQUIRED)
add_executable(towr-demo towr_demo.cc)
target_link_libraries(towr-demo PUBLIC towr::towr ifopt::ifopt_ipopt)
