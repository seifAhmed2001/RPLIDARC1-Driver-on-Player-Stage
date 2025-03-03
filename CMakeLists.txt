cmake_minimum_required(VERSION 3.10)

# Build deps first
execute_process(
    COMMAND bash -c "cd ./robotics-deps && ./install-deps.sh"
    WORKING_DIRECTORY ${CMAKE_SOURCE_DIR}
    RESULT_VARIABLE SCRIPT_RESULT
)

# Check if the script executed successfully
if (SCRIPT_RESULT)
    message(FATAL_ERROR "Dependencies failed to build with exit code ${SCRIPT_RESULT}")
endif()

project(RPLidarPlugin)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC")

# Define base paths
set(PLAYER_INSTALL "./robotics-deps/player")
set(RPLIDAR_SDK "./robotics-deps/rplidar_sdk")

# Include directories
include_directories(
    ${RPLIDAR_SDK}/sdk/include
    ${PLAYER_INSTALL}/include
    ${PLAYER_INSTALL}/include/player-3.1
    ${PLAYER_INSTALL}/include/player-3.1/libplayercore
    ${PLAYER_INSTALL}/include/player-3.1/libplayerinterface
    /usr/include/tirpc
)

# Link directories
link_directories(
    ${PLAYER_INSTALL}/lib
    ${RPLIDAR_SDK}/output/Linux/Release
)

# Source file
set(SOURCE_FILES rplidar.cpp)

# Shared library target
add_library(rplidar SHARED ${SOURCE_FILES})

# Link libraries
target_link_libraries(rplidar playercore tirpc sl_lidar_sdk pthread)

# Install rule to copy the shared library to the desired directory
set(TARGET_INSTALL_PATH "./robotics-deps/player/lib")
add_custom_command(
    TARGET rplidar POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:rplidar> ${TARGET_INSTALL_PATH}
    COMMENT "Copying librplidar.so to ${TARGET_INSTALL_PATH}"
)
