# TODO: We still have some ROS dependencies in here. 
# We should clean this up later. 

add_library(gril_calib STATIC
    LidarOdometry.cpp
    ImuProcessor.cpp
    Gril_Calib.cpp
    preprocess.cpp
    CalibratorDriver.cpp
    ../3rdparty/ikd-Tree/ikd_Tree.cpp
)
add_library(gril_calib::gril_calib ALIAS gril_calib)

add_dependencies(gril_calib
    ${${PROJECT_NAME}_EXPORTED_TARGETS}
    ${catkin_EXPORTED_TARGETS}
)

target_include_directories(gril_calib
    PUBLIC
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
        $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty>
        $<INSTALL_INTERFACE:${CMAKE_INSTALL_INCLUDEDIR}>
        ${catkin_INCLUDE_DIRS}
    PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CERES_INCLUDE_DIRS}
        ${Python3_INCLUDE_DIRS}
)

find_package(fmt REQUIRED)

add_subdirectory(${CMAKE_CURRENT_SOURCE_DIR}/../3rdparty/Fusion 3rdparty/Fusion/)

target_link_libraries(gril_calib
    PUBLIC
        ${PCL_LIBRARIES}
        Eigen3::Eigen
        fmt::fmt
        Fusion
    PRIVATE
        ${catkin_LIBRARIES}
        ${CERES_LIBRARIES}
        ${Python3_LIBRARIES}
)

target_compile_options(gril_calib PRIVATE -Wframe-larger-than=16384)

set_target_properties(gril_calib PROPERTIES
    CXX_STANDARD 17
    CXX_STANDARD_REQUIRED ON
)
