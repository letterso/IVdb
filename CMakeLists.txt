cmake_minimum_required(VERSION 3.10)
project(vox_comparison)

set(CMAKE_CXX_STANDARD 17)

include(CTest)
include(cmake/static_check.cmake)

# Find required packages
find_package(TBB REQUIRED)
find_package(PCL REQUIRED)
find_package(Eigen3 REQUIRED)

# Define source files
set(SOURCES
    ivdb/ivdb.cpp
    main.cpp
)

# Add executable
add_executable(vox_comparison ${SOURCES})
target_link_libraries(vox_comparison 
    TBB::tbb
    ${PCL_LIBRARIES})
target_include_directories(vox_comparison PRIVATE
    ${PCL_INCLUDE_DIRS}
    ${EIGEN3_INCLUDE_DIR})

if(BUILD_TESTING)
    add_executable(ivdb_nearest_neighbor_test
        ivdb/ivdb.cpp
        tests/ivdb_nearest_neighbor_test.cpp)
    target_link_libraries(ivdb_nearest_neighbor_test
        TBB::tbb
        ${PCL_LIBRARIES})
    target_include_directories(ivdb_nearest_neighbor_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty
        ${PCL_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIR})
    add_test(NAME ivdb_nearest_neighbor_test COMMAND ivdb_nearest_neighbor_test)

    add_executable(ivox3d_topk_test
        tests/ivox3d_topk_test.cpp)
    target_link_libraries(ivox3d_topk_test
        TBB::tbb
        ${PCL_LIBRARIES})
    target_include_directories(ivox3d_topk_test PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}
        ${CMAKE_CURRENT_SOURCE_DIR}/3rdparty
        ${PCL_INCLUDE_DIRS}
        ${EIGEN3_INCLUDE_DIR})
    add_test(NAME ivox3d_topk_test COMMAND ivox3d_topk_test)
endif()
