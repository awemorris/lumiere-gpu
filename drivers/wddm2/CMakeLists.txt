cmake_minimum_required(VERSION 3.16)
project(ghci_wddm2 C)

set(CMAKE_C_STANDARD 11)
set(CMAKE_C_STANDARD_REQUIRED ON)

option(GHCI_BUILD_TESTS "Build host mock_dxgkrnl and unit tests" ON)

add_subdirectory(compiler)
add_subdirectory(umd/vk)
add_subdirectory(umd/d3d)

if (GHCI_BUILD_TESTS)
    enable_testing()
    add_subdirectory(tests)
endif()
