# mbelib-neo for the speech of DMR, C4FM, P25 and NXDN (AMBE, IMBE), shared by
# ch_tetra_demodulator and ch_extravhf_decoder. Taken from our fork at a fixed
# commit, so that later changes there do not reach this build. Provides the
# target mbe-static and the variable MBELIB_NEO_INCLUDE.
#
# The TETRA decoder of mbelib-neo is left out: TETRA speech here is decoded by
# the ETSI reference codec, and nothing in this program calls it.
if (NOT TARGET mbe-static)
    set(MBELIB_NEO_COMMIT b29e344)
    set(MBELIB_NEO_DIR ${CMAKE_BINARY_DIR}/mbelib-neo)
    if (NOT EXISTS ${MBELIB_NEO_DIR}/CMakeLists.txt)
        message("Downloading mbelib-neo ${MBELIB_NEO_COMMIT}")
        file(DOWNLOAD https://codeload.github.com/UnImAtrIXzEr0/mbelib-neo/tar.gz/${MBELIB_NEO_COMMIT} ${CMAKE_BINARY_DIR}/mbelib-neo.tar.gz STATUS MBELIB_NEO_DL)
        list(GET MBELIB_NEO_DL 0 MBELIB_NEO_DL_CODE)
        if (NOT MBELIB_NEO_DL_CODE EQUAL 0)
            message(FATAL_ERROR "mbelib-neo download failed: ${MBELIB_NEO_DL}")
        endif ()
        file(MAKE_DIRECTORY ${CMAKE_BINARY_DIR}/mbelib-neo-unpack)
        execute_process(COMMAND ${CMAKE_COMMAND} -E tar xfz ${CMAKE_BINARY_DIR}/mbelib-neo.tar.gz WORKING_DIRECTORY ${CMAKE_BINARY_DIR}/mbelib-neo-unpack)
        file(GLOB MBELIB_NEO_CONTENT ${CMAKE_BINARY_DIR}/mbelib-neo-unpack/mbelib-neo-*)
        file(RENAME ${MBELIB_NEO_CONTENT} ${MBELIB_NEO_DIR})
        # build file only: without the TETRA decoder, and its uninstall target must not
        # clash with the one of this program
        file(READ "${MBELIB_NEO_DIR}/CMakeLists.txt" MBELIB_NEO_CMAKE)
        string(REGEX REPLACE "\n[ \t]*src/tetra/[a-z0-9_]+\\.c" "" MBELIB_NEO_CMAKE "${MBELIB_NEO_CMAKE}")
        string(REGEX REPLACE "add_custom_target\\([ \t\r\n]*uninstall" "add_custom_target(mbelib_neo_uninstall" MBELIB_NEO_CMAKE "${MBELIB_NEO_CMAKE}")
        file(WRITE "${MBELIB_NEO_DIR}/CMakeLists.txt" "${MBELIB_NEO_CMAKE}")
    endif ()
    set(MBELIB_BUILD_TESTS OFF CACHE BOOL "" FORCE)
    set(MBELIB_BUILD_EXAMPLES OFF CACHE BOOL "" FORCE)
    set(MBELIB_BUILD_DOCS OFF CACHE BOOL "" FORCE)
    set(MBELIB_WARNINGS_AS_ERRORS OFF CACHE BOOL "" FORCE)
    # the binaries are distributed: no tuning for the CPU of the build machine
    set(MBELIB_ENABLE_NATIVE OFF CACHE BOOL "" FORCE)
    add_subdirectory(${MBELIB_NEO_DIR} ${CMAKE_BINARY_DIR}/mbelib-neo-build EXCLUDE_FROM_ALL)
    set_target_properties(mbe-static PROPERTIES POSITION_INDEPENDENT_CODE ON)
endif ()
set(MBELIB_NEO_INCLUDE ${CMAKE_BINARY_DIR}/mbelib-neo/include/mbelib-neo)
