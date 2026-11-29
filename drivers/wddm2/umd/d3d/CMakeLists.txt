add_library(ghci_d3d_frontend STATIC
    compiler/dxbc_container.c
    compiler/dxil_bitcode.c
    compiler/dxil_to_ir.c
    compiler/dxbc_to_ir.c
)

target_include_directories(ghci_d3d_frontend PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/inc
    ${CMAKE_SOURCE_DIR}/common/include
    ${CMAKE_SOURCE_DIR}/../../include
    ${CMAKE_SOURCE_DIR}/compiler/compat
    ${CMAKE_SOURCE_DIR}/compiler/zed
    ${CMAKE_SOURCE_DIR}/compiler/zed/drivers/gpu/ghci/compiler
)

target_link_libraries(ghci_d3d_frontend PUBLIC ghci_compiler)

add_library(ghci_umd SHARED
    src/d3d12_adapter.c
    src/d3d12_cmdlist.c
    src/d3d12_pso.c
    src/d3d12_resource.c
    ghci_umd.def
)

target_link_libraries(ghci_umd PRIVATE ghci_d3d_frontend ghci_compiler)

if (NOT MSVC)
    target_compile_options(ghci_d3d_frontend PRIVATE -Wall -Wextra -Werror)
    target_compile_options(ghci_umd PRIVATE -Wall -Wextra -Werror)
endif()
