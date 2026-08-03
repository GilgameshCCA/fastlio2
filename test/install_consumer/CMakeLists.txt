cmake_minimum_required(VERSION 3.13)
project(fast_lio_install_consumer LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(fast_lio CONFIG REQUIRED)
find_package(Threads REQUIRED)

add_executable(fast_lio_install_consumer
  main.cpp
  consumer_support.cpp
)
target_link_libraries(fast_lio_install_consumer PRIVATE
  fast_lio::core
  Threads::Threads
)
