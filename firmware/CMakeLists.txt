cmake_minimum_required(VERSION 3.16)
# The motors' code is this repository's root (a component); TesserAPI,
# TesserUI, TesserKIT, TesserMotion and NowTP are found through
# TESSERAPI_PATH, TESSERUI_PATH, TESSERKIT_PATH, TESSERMOTION_PATH and
# NOWTP_PATH, by default checkouts next to this repository.
get_filename_component(MOTOPHONIQUE_PATH "${CMAKE_CURRENT_LIST_DIR}/.." ABSOLUTE)
set(EXTRA_COMPONENT_DIRS "${MOTOPHONIQUE_PATH}")
foreach(dep TesserAPI TesserUI TesserKIT TesserMotion NowTP)
    string(TOUPPER ${dep} DEP)
    if(DEFINED ENV{${DEP}_PATH})
        get_filename_component(${DEP}_PATH "$ENV{${DEP}_PATH}" ABSOLUTE)
    else()
        get_filename_component(${DEP}_PATH "${MOTOPHONIQUE_PATH}/../${dep}" ABSOLUTE)
    endif()
    if(NOT EXISTS "${${DEP}_PATH}/CMakeLists.txt")
        message(FATAL_ERROR "${dep} not found at ${${DEP}_PATH}: clone it there, or set ${DEP}_PATH")
    endif()
    list(APPEND EXTRA_COMPONENT_DIRS "${${DEP}_PATH}")
endforeach()
# A warning for each checkout that isn't the commit deps.lock pins.
include("${MOTOPHONIQUE_PATH}/cmake/deps.cmake")
foreach(dep TesserAPI TesserUI TesserKIT TesserMotion NowTP)
    string(TOUPPER ${dep} DEP)
    motophonique_check_sibling(${dep} "${${DEP}_PATH}")
endforeach()
# TesserKIT's shared settings, then this firmware's own, which win. They
# apply to a new sdkconfig only.
set(SDKCONFIG_DEFAULTS "${TESSERKIT_PATH}/cmake/app.defaults;${CMAKE_CURRENT_LIST_DIR}/sdkconfig.defaults")
include($ENV{IDF_PATH}/tools/cmake/project.cmake)
include("${TESSERKIT_PATH}/cmake/lto.cmake")
project(ballet_motophonique)
tesserkit_lto()  # link-time optimisation of TesserKIT, TesserAPI and NowTP
