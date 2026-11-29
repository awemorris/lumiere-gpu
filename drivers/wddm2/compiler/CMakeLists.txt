add_library(ghci_compiler STATIC
    zed/drivers/gpu/compiler/spirv.c
    zed/drivers/gpu/compiler/optimize.c
    zed/drivers/gpu/ghci/compiler/gsi1-compile.c
    zed/drivers/gpu/ghci/compiler/gsi1-encode.c
    zed/drivers/gpu/ghci/compiler/gsi1-image.c
    zed/drivers/gpu/ghci/compiler/gsi1-io.c
    zed/drivers/gpu/ghci/compiler/gsi1-memory.c
    zed/drivers/gpu/ghci/compiler/gsi1-schedule.c
    zed/drivers/gpu/ghci/compiler/gsi1-spill.c
    zed/drivers/gpu/ghci/compiler/gsi1-texture.c
)

target_include_directories(ghci_compiler PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/compat
    ${CMAKE_CURRENT_SOURCE_DIR}/zed
    ${CMAKE_CURRENT_SOURCE_DIR}/zed/drivers/gpu/ghci/compiler
)

if (MSVC)
    target_compile_options(ghci_compiler PRIVATE /W3)
else()
    target_compile_options(ghci_compiler PRIVATE -Wall -Wextra)
endif()
