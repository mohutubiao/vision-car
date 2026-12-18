# The following lines of boilerplate have to be in your project's
# CMakeLists in this exact order for cmake to work correctly
cmake_minimum_required(VERSION 3.16)

# Add this line to disable the specific warning
add_compile_options(-Wno-missing-field-initializers)

include($ENV{IDF_PATH}/tools/cmake/project.cmake)
# "Trim" the build. Include the minimal set of components, main, and anything it depends on.
idf_build_set_property(MINIMAL_BUILD ON)

set(PROJECT_VER "2.4.2")
project(xiaozhi)

idf_build_get_property(project_sdkconfig_cmake SDKCONFIG_CMAKE)
include("${project_sdkconfig_cmake}")
if(CONFIG_BOARD_TYPE_S3_ROBOT_V2)
    include(${CMAKE_CURRENT_LIST_DIR}/scripts/s3_robot_v2_transport.cmake)
endif()
