cmake_minimum_required(VERSION 3.25)
project(OpenADIRU VERSION 0.2.0 LANGUAGES C)

set(CMAKE_C_STANDARD 23)
set(CMAKE_C_STANDARD_REQUIRED ON)
set(CMAKE_C_EXTENSIONS OFF)

option(OPENADIRU_BUILD_SHARED   "Build OpenADIRU as a shared library (DLL/SO)" OFF)
option(OPENADIRU_BUILD_EXAMPLES "Build example executables" ON)
option(OPENADIRU_BUILD_TESTS    "Build CTest unit & simulation test suite" ON)

set(OPENADIRU_SOURCES
    src/adc/adc_math.c
    src/adc/adc.c
    src/converter.c
    src/geo.c
    src/vincenty.c
    src/wmm/wmm.c
    src/iru/iru.c
    src/iru/iru_mech.c
    src/iru/iru_eskf.c
    src/iru/iru_align.c
    src/wind.c
)

if(OPENADIRU_BUILD_SHARED)
    add_library(openadiru SHARED ${OPENADIRU_SOURCES})
    target_compile_definitions(openadiru
        PUBLIC  OPENADIRU_SHARED
        PRIVATE OPENADIRU_BUILDING
    )
    set_target_properties(openadiru PROPERTIES
        C_VISIBILITY_PRESET hidden
        VISIBILITY_INLINES_HIDDEN ON
    )
else()
    add_library(openadiru STATIC ${OPENADIRU_SOURCES})
endif()

add_library(openadiru::openadiru ALIAS openadiru)

target_include_directories(openadiru
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:include>
)

if(UNIX AND NOT APPLE)
    target_link_libraries(openadiru PUBLIC m)
endif()

function(openadiru_apply_warnings target_name)
    if(MSVC)
        target_compile_options(${target_name} PRIVATE /W4 /utf-8)
        target_compile_definitions(${target_name} PRIVATE _CRT_SECURE_NO_WARNINGS)
    else()
        target_compile_options(${target_name} PRIVATE -Wall -Wextra -Wpedantic)
        if(WIN32)
            target_compile_definitions(${target_name} PRIVATE _CRT_SECURE_NO_WARNINGS)
        endif()
    endif()
endfunction()

openadiru_apply_warnings(openadiru)

# Install rules for downstream CMake consumption
include(GNUInstallDirs)
install(TARGETS openadiru
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/openadiru DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

# Example demo executable
if(OPENADIRU_BUILD_EXAMPLES)
    add_executable(openadiru_demo examples/demo.c)
    target_link_libraries(openadiru_demo PRIVATE openadiru::openadiru)
    openadiru_apply_warnings(openadiru_demo)
endif()

# Modular CTest suite
if(OPENADIRU_BUILD_TESTS)
    enable_testing()
    foreach(_test IN ITEMS test_adc test_vincenty test_wmm test_iru test_wind)
        add_executable(${_test} tests/${_test}.c)
        target_link_libraries(${_test} PRIVATE openadiru::openadiru)
        openadiru_apply_warnings(${_test})
        add_test(NAME ${_test} COMMAND ${_test})
    endforeach()
endif()
