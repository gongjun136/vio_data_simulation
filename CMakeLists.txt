set(PROJECT_NAME imuSimWithPointLine)

project(${PROJECT_NAME})
cmake_minimum_required(VERSION 2.8)

# linux 交叉编译选项
if(NOT WIN32)
  set(LIB_PREFIX "")
else() # in Windows
  message(STATUS "Test in Windows")
  set(VCPKG_ROOT_DIR "E:/vcpkg_test/vcpkg/") # vcpkg包的根目录
  set(CMAKE_PREFIX_PATH "${VCPKG_ROOT_DIR}installed/x64-windows/")
  include("${VCPKG_ROOT_DIR}scripts/buildsystems/vcpkg.cmake")
  add_compile_options(/EHsc) # 启用 try() catch() 异常处理机制
  add_definitions(-DNOMINMAX)
  add_compile_options("/bigobj")
  # 在 MSVC 下，M_PI 默认不会被定义。 需要在 包含 <cmath> / <math.h> 之前 添加以下宏定义：
  add_compile_definitions(_USE_MATH_DEFINES)
  set(LIB_PREFIX "lib")
endif()

add_definitions(-DROOT_DIR="${CMAKE_CURRENT_SOURCE_DIR}/") # 设置项目根目录路径

# SET(CMAKE_BUILD_TYPE Debug) # Release, RelWithDebInfo , Debug

set(EXECUTABLE_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/bin)
set(LIBRARY_OUTPUT_PATH ${PROJECT_SOURCE_DIR}/lib)

set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -std=c++11")
# set(CMAKE_C_FLAGS "${CMAKE_C_FLAGS}  -Wall  -O3 -march=native ")
# set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -Wall  -O3 -march=native")

find_package(Eigen3 REQUIRED)
find_package(OpenCV REQUIRED)
find_package(Sophus REQUIRED)

include_directories(
  ${EIGEN3_INCLUDE_DIR} ${SOPHUS_INCLUDE_DIR} # for both sophus and
                                              # geographiclib
  ${OPENCV_INCLUDE_DIR})

list(APPEND LINK_LIBS ${OpenCV_LIBS} ${Sophus_LIBRARIES})

if(CMAKE_SYSTEM_NAME STREQUAL "Linux")
  find_package(catkin REQUIRED COMPONENTS roscpp rospy std_msgs rosbag)
  include_directories(${catkin_INCLUDE_DIRS} src)
  add_executable(
    data_gen_rosbag
    main/gener_alldata_rosbag.cc
    src/param.h
    src/param.cpp
    src/utilities.h
    src/utilities.cpp
    src/imu.h
    src/imu.cpp)
  target_link_libraries(data_gen_rosbag ${LINK_LIBS} ${catkin_LIBRARIES})
endif()

add_executable(
  data_gen
  main/gener_alldata.cpp
  src/param.h
  src/param.cpp
  src/utilities.h
  src/utilities.cpp
  src/imu.h
  src/imu.cpp)
target_link_libraries(data_gen ${LINK_LIBS})
