cmake_minimum_required(VERSION 3.25)

# Single source of truth for version: parse MAJOR.MINOR.PATCH from include/openadiru/export.h
set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS
    "${CMAKE_CURRENT_SOURCE_DIR}/include/openadiru/export.h"
)
file(READ "${CMAKE_CURRENT_SOURCE_DIR}/include/openadiru/export.h" _OPENADIRU_EXPORT_H)
string(REGEX MATCH "#define[ \t]+OPENADIRU_VERSION_MAJOR[ \t]+([0-9]+)" _ "${_OPENADIRU_EXPORT_H}")
set(_OPENADIRU_VER_MAJOR "${CMAKE_MATCH_1}")
string(REGEX MATCH "#define[ \t]+OPENADIRU_VERSION_MINOR[ \t]+([0-9]+)" _ "${_OPENADIRU_EXPORT_H}")
set(_OPENADIRU_VER_MINOR "${CMAKE_MATCH_1}")
string(REGEX MATCH "#define[ \t]+OPENADIRU_VERSION_PATCH[ \t]+([0-9]+)" _ "${_OPENADIRU_EXPORT_H}")
set(_OPENADIRU_VER_PATCH "${CMAKE_MATCH_1}")
if("${_OPENADIRU_VER_MAJOR}" STREQUAL "" OR "${_OPENADIRU_VER_MINOR}" STREQUAL "" OR "${_OPENADIRU_VER_PATCH}" STREQUAL "")
    message(FATAL_ERROR "Failed to parse OPENADIRU_VERSION_* from include/openadiru/export.h")
endif()

project(OpenADIRU
    VERSION "${_OPENADIRU_VER_MAJOR}.${_OPENADIRU_VER_MINOR}.${_OPENADIRU_VER_PATCH}"
    LANGUAGES C
)

include(GNUInstallDirs)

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

target_compile_features(openadiru PUBLIC c_std_23)
set_target_properties(openadiru PROPERTIES
    C_EXTENSIONS OFF
    VERSION ${PROJECT_VERSION}
    SOVERSION ${PROJECT_VERSION_MAJOR}
)

target_include_directories(openadiru
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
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

# Install rules & package exports (CMake find_package + pkg-config)
include(CMakePackageConfigHelpers)

install(TARGETS openadiru
    EXPORT OpenADIRUTargets
    ARCHIVE DESTINATION ${CMAKE_INSTALL_LIBDIR}
    LIBRARY DESTINATION ${CMAKE_INSTALL_LIBDIR}
    RUNTIME DESTINATION ${CMAKE_INSTALL_BINDIR}
)
install(DIRECTORY include/openadiru DESTINATION ${CMAKE_INSTALL_INCLUDEDIR})

install(EXPORT OpenADIRUTargets
    FILE OpenADIRUTargets.cmake
    NAMESPACE openadiru::
    DESTINATION ${CMAKE_INSTALL_LIBDIR}/cmake/OpenADIRU
)

configure_package_config_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/OpenADIRUConfig.cmake.in"
    "${CMAKE_CURRENT_BINARY_DIR}/OpenADIRUConfig.cmake"
    INSTALL_DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/OpenADIRU"
)
write_basic_package_version_file(
    "${CMAKE_CURRENT_BINARY_DIR}/OpenADIRUConfigVersion.cmake"
    VERSION ${PROJECT_VERSION}
    COMPATIBILITY SameMajorVersion
)
install(FILES
    "${CMAKE_CURRENT_BINARY_DIR}/OpenADIRUConfig.cmake"
    "${CMAKE_CURRENT_BINARY_DIR}/OpenADIRUConfigVersion.cmake"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/cmake/OpenADIRU"
)

file(RELATIVE_PATH OPENADIRU_PC_PREFIX_REL
    "${CMAKE_CURRENT_BINARY_DIR}/${CMAKE_INSTALL_LIBDIR}/pkgconfig"
    "${CMAKE_CURRENT_BINARY_DIR}"
)
string(REGEX REPLACE "/$" "" OPENADIRU_PC_PREFIX_REL "${OPENADIRU_PC_PREFIX_REL}")

set(OPENADIRU_PC_LIBS_EXTRA "")
set(OPENADIRU_PC_LIBS_PRIVATE "")
set(OPENADIRU_PC_CFLAGS "")
if(UNIX AND NOT APPLE)
    if(OPENADIRU_BUILD_SHARED)
        set(OPENADIRU_PC_LIBS_PRIVATE "-lm")
    else()
        set(OPENADIRU_PC_LIBS_EXTRA " -lm")
    endif()
endif()
if(OPENADIRU_BUILD_SHARED)
    set(OPENADIRU_PC_CFLAGS " -DOPENADIRU_SHARED")
endif()

configure_file(
    "${CMAKE_CURRENT_SOURCE_DIR}/cmake/openadiru.pc.in"
    "${CMAKE_CURRENT_BINARY_DIR}/openadiru.pc"
    @ONLY
)
install(FILES "${CMAKE_CURRENT_BINARY_DIR}/openadiru.pc"
    DESTINATION "${CMAKE_INSTALL_LIBDIR}/pkgconfig"
)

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
