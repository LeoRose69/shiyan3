cmake_minimum_required(VERSION 3.0)
project(estun_s5_test)

set(CMAKE_CXX_STANDARD 11)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

include_directories(${CMAKE_SOURCE_DIR})

# --- OpenCV ---
find_package(OpenCV REQUIRED)
include_directories(${OpenCV_INCLUDE_DIRS})

# --- MVS (Hikrobot) ---
include_directories(/opt/MVS/include)
link_directories(/opt/MVS/lib/64)

set(SOURCES
    main.cpp
    ./src/axis.cpp
    ./src/roscomm.cpp
    ./src/general_6s.cpp
)

add_executable(run_robot ${SOURCES})

target_link_libraries(run_robot
    ${CMAKE_SOURCE_DIR}/src/libethercat.a
    MvCameraControl
    ${OpenCV_LIBS}
    rt
    pthread
)
