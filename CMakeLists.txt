cmake_minimum_required(VERSION 3.10)
project(RPLidarPlugin)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -fPIC")

# Define base paths
set(ROBOTICS_INSTALL "/home/lab01/Robotics/install")
set(RPLIDAR_SDK "/home/lab01/Robotics/rplidar_sdk")

# Include directories
include_directories(
    ${ROBOTICS_INSTALL}/include
    ${RPLIDAR_SDK}/sdk/include
    ${ROBOTICS_INSTALL}/include/player-3.1
    ${ROBOTICS_INSTALL}/include/player-3.1/libplayercore
    ${ROBOTICS_INSTALL}/include/player-3.1/libplayerinterface
    /usr/include/tirpc
)

# Link directories
link_directories(
    ${ROBOTICS_INSTALL}/lib
    ${RPLIDAR_SDK}/output/Linux/Release
)

# Source file
set(SOURCE_FILES rplidar.cpp)

# Shared library target
add_library(rplidar SHARED ${SOURCE_FILES})

# Link libraries
target_link_libraries(rplidar playercore tirpc sl_lidar_sdk pthread)

# Install rule to copy the shared library to the desired directory
set(TARGET_INSTALL_PATH "/home/lab01/Robotics/install/lib")
add_custom_command(
    TARGET rplidar POST_BUILD
    COMMAND ${CMAKE_COMMAND} -E copy $<TARGET_FILE:rplidar> ${TARGET_INSTALL_PATH}
    COMMENT "Copying librplidar.so to ${TARGET_INSTALL_PATH}"
)
