add_library(ghci_vk SHARED
    ghci_vk_entry.c
    ${CMAKE_SOURCE_DIR}/common/src/ghci_os_win32.c
    ghci_vk_win32.def
)

target_include_directories(ghci_vk PRIVATE
    ${CMAKE_SOURCE_DIR}/common/include
    ${CMAKE_SOURCE_DIR}/../../include
    ${CMAKE_SOURCE_DIR}/compiler/compat
    ${CMAKE_SOURCE_DIR}/compiler/zed
    ${CMAKE_SOURCE_DIR}/compiler/zed/drivers/gpu/ghci/compiler
)

target_link_libraries(ghci_vk PRIVATE ghci_compiler)

if (NOT MSVC)
    target_compile_options(ghci_vk PRIVATE -Wall -Wextra -Werror)
endif()
