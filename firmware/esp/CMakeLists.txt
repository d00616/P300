# P300 XIAO firmware (ESP-IDF). Build: see README.md
cmake_minimum_required(VERSION 3.16)

# Version from firmware/VERSION, the same as the AVR firmware: "X.Y.Z" on the release tag vX.Y.Z, otherwise
# "X.Y.Z-<commit>" and "+" for uncommitted changes (update_manifest.c reads both as X.Y.Z).
file(STRINGS ${CMAKE_CURRENT_LIST_DIR}/../VERSION P300_VER LIMIT_COUNT 1)
execute_process(COMMAND git describe --tags --exact-match --match "v${P300_VER}" WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                RESULT_VARIABLE p300_tag OUTPUT_QUIET ERROR_QUIET)
execute_process(COMMAND git rev-parse --short=8 HEAD WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                RESULT_VARIABLE p300_git OUTPUT_VARIABLE p300_hash OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
execute_process(COMMAND git diff --quiet HEAD -- .. WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                RESULT_VARIABLE p300_dirty OUTPUT_QUIET ERROR_QUIET)
if(NOT p300_git EQUAL 0)
    set(PROJECT_VER "${P300_VER}")
elseif(p300_tag EQUAL 0 AND p300_dirty EQUAL 0)
    set(PROJECT_VER "${P300_VER}")
else()
    set(PROJECT_VER "${P300_VER}-${p300_hash}")
    if(NOT p300_dirty EQUAL 0)
        set(PROJECT_VER "${PROJECT_VER}+")
    endif()
endif()
if(p300_git EQUAL 0) # configure again after a commit (new hash) or a change in the index
    execute_process(COMMAND git rev-parse --absolute-git-dir WORKING_DIRECTORY ${CMAKE_CURRENT_LIST_DIR}
                    OUTPUT_VARIABLE p300_gitdir OUTPUT_STRIP_TRAILING_WHITESPACE ERROR_QUIET)
    set_property(DIRECTORY APPEND PROPERTY CMAKE_CONFIGURE_DEPENDS ${p300_gitdir}/HEAD ${p300_gitdir}/index
                 ${CMAKE_CURRENT_LIST_DIR}/../VERSION)
endif()

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
project(p300-esp)
