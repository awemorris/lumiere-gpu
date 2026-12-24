add_library(mock_dxgkrnl STATIC
    mock_dxgkrnl/mock_dxgkrnl.c
    mock_dxgkrnl/mock_ghci_hw.c
    ${CMAKE_SOURCE_DIR}/kmd/src/hw_init.c
    ${CMAKE_SOURCE_DIR}/kmd/src/hw_irq.c
    ${CMAKE_SOURCE_DIR}/kmd/src/ring.c
    ${CMAKE_SOURCE_DIR}/kmd/src/vidmm_segments.c
    ${CMAKE_SOURCE_DIR}/kmd/src/vidmm_paging.c
    ${CMAKE_SOURCE_DIR}/kmd/src/session_mgr.c
    ${CMAKE_SOURCE_DIR}/kmd/src/flat_validate.c
    ${CMAKE_SOURCE_DIR}/kmd/src/submit.c
    ${CMAKE_SOURCE_DIR}/kmd/src/tdr_dbg.c
    ${CMAKE_SOURCE_DIR}/kmd/src/disp_vidpn.c
    ${CMAKE_SOURCE_DIR}/kmd/src/pnp_power.c
    ${CMAKE_SOURCE_DIR}/kmd/src/driver_entry.c
)

target_compile_definitions(mock_dxgkrnl PUBLIC GHCI_HOST_TEST=1 _POSIX_C_SOURCE=200809L)
target_include_directories(mock_dxgkrnl PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/mock_dxgkrnl
    ${CMAKE_SOURCE_DIR}/kmd/inc
    ${CMAKE_SOURCE_DIR}/common/include
    ${CMAKE_SOURCE_DIR}/../../include
)
target_compile_options(mock_dxgkrnl PRIVATE -Wall -Wextra -Werror)

foreach(t test_session_virt test_flat_validator test_ring_wrap test_vidpn_disp2)
    add_executable(${t} ${t}.c)
    target_link_libraries(${t} PRIVATE mock_dxgkrnl)
    target_compile_options(${t} PRIVATE -Wall -Wextra -Werror)
    add_test(NAME ${t} COMMAND ${t})
endforeach()

add_executable(test_ghci_v11
    test_ghci_v11.c
    ${CMAKE_SOURCE_DIR}/umd/d3d/src/d3d12_adapter.c
    ${CMAKE_SOURCE_DIR}/umd/d3d/src/d3d12_cmdlist.c
    ${CMAKE_SOURCE_DIR}/umd/vk/ghci_vk_entry.c
)
target_link_libraries(test_ghci_v11 PRIVATE mock_dxgkrnl ghci_d3d_frontend ghci_compiler)
target_compile_options(test_ghci_v11 PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_ghci_v11 COMMAND test_ghci_v11)

add_executable(test_compiler test_compiler.c)
target_link_libraries(test_compiler PRIVATE ghci_d3d_frontend ghci_compiler)
target_compile_options(test_compiler PRIVATE -Wall -Wextra -Werror)
add_test(NAME test_compiler COMMAND test_compiler)
