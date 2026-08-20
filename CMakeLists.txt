
cmake_minimum_required(VERSION 3.16)

project(calib VERSION 0.1 LANGUAGES CXX)

# for vtk
enable_language(C)

set(CMAKE_AUTOUIC ON)
set(CMAKE_AUTOMOC ON)
set(CMAKE_AUTORCC ON)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_FLAGS "${CMAKE_CXX_FLAGS} -O3")

# libs/ 의존 라이브러리를 절대경로 대신 실행파일 위치 기준 상대경로($ORIGIN)로 찾도록 설정
set(CMAKE_BUILD_RPATH_USE_ORIGIN ON)

if(POLICY CMP0167)
  cmake_policy(SET CMP0167 OLD)
endif()

find_package(QT NAMES Qt6 Qt5 REQUIRED COMPONENTS Core Widgets)
find_package(Qt${QT_VERSION_MAJOR} REQUIRED COMPONENTS Core Widgets)

# Conan? : package manager
# sophus
find_package(Eigen3 REQUIRED)
find_package(VTK 9.1 REQUIRED)
find_package(PCL 1.12 REQUIRED)

# /usr/local/lib/cmake/sick_safetyscanners_base/sick_safetyscaners_baseConfig.cmake
find_package(sick_safetyscanners_base REQUIRED)

# 링크는 시스템/홈 경로가 아니라 프로젝트에 함께 들고 있는 libs/ 사본을 쓰도록 강제
set_target_properties(sick_safetyscanners_base::sick_safetyscanners_base PROPERTIES
    IMPORTED_LOCATION "${CMAKE_SOURCE_DIR}/libs/libsick_safetyscanners_base.so"
    IMPORTED_LOCATION_RELEASE "${CMAKE_SOURCE_DIR}/libs/libsick_safetyscanners_base.so"
)

find_package(OpenCV REQUIRED)

# orbbec SDK
# set(OrbbecSKD_DIR "$ENV{HOME}/OrbbecSDK")
# find_package(OrbbecSDK REQUIRED)

set(Orbbec_SDK_DIR "$ENV{HOME}/libs/OrbbecSDK/SDK")
include_directories(${Orbbec_SDK_DIR}/include)
# OrbbecSDK, liblive555, libob_usb 는 libs/ 에 복사해둔 사본을 링크
link_directories(${CMAKE_SOURCE_DIR}/libs)

find_package(PDAL REQUIRED)

# set(CMAKE_PREFIX_PATH "/home/ms//depthai-core/build/install/lib/cmake/depthai" ${CMAKE_PREFIX_PATH})
# find_package(depthai REQUIRED)


set(PROJECT_SOURCES
    main.cpp
    mainwindow.cpp
    utile.cpp
    config.cpp
    lidar.cpp
    auto_calibration.cpp
    cv_to_qt.cpp
    cam.cpp
    charuco.cpp
    line.cpp
    reflect_panel.cpp
)

set(PROJECT_HEADERS
    mainwindow.h
    global_defines.h
    utile.h
    config.h
    color.h
    lidar.h
    nanoflann.hpp
    auto_calibration.h
    cv_to_qt.h
    cam.h
    charuco.h
    line.h
    reflect_panel.h
)

set(PROJETC_UI
    mainwindow.ui
)

add_executable(${PROJECT_NAME}
     ${PROJECT_SOURCES}
     ${PROJECT_HEADERS}
     ${PROJETC_UI}
)

target_link_libraries(${PROJECT_NAME} PRIVATE Qt${QT_VERSION_MAJOR}::Core Qt${QT_VERSION_MAJOR}::Widgets)
target_link_libraries(${PROJECT_NAME} PRIVATE Eigen3::Eigen)
target_link_libraries(${PROJECT_NAME} PRIVATE ${VTK_LIBRARIES})
target_link_libraries(${PROJECT_NAME} PRIVATE ${PCL_LIBRARIES})

# /usr/local/lib/cmake/sick_safetyscanners_base/sick_safetyscaners_baseTargets.cmake 의
# add_library(sick_safetyscanners_base::sick_safetyscanners_base SHARED IMPORTED) -> 59번째 줄
target_link_libraries(${PROJECT_NAME} PRIVATE sick_safetyscanners_base::sick_safetyscanners_base)

target_link_libraries(${PROJECT_NAME} PRIVATE ${OpenCV_LIBS})
target_link_libraries(${PROJECT_NAME} PRIVATE OrbbecSDK)
# target_link_libraries(${PROJECT_NAME} PRIVATE depthai::core depthai::opencv)
target_link_libraries(${PROJECT_NAME} PRIVATE pdal_base )#pdal_util

set_target_properties(${PROJECT_NAME} PROPERTIES
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build"
    BUILD_RPATH "$ORIGIN/../libs"
)

# 반사테이프 실기 진단용 독립 실행파일: SICK SDK만 링크(Qt/PCL/VTK 불필요)
add_executable(probe_reflect probe_reflect.cpp)
set_target_properties(probe_reflect PROPERTIES
    AUTOMOC OFF AUTOUIC OFF AUTORCC OFF
    RUNTIME_OUTPUT_DIRECTORY "${CMAKE_SOURCE_DIR}/build"
    BUILD_RPATH "$ORIGIN/../libs"
)
target_link_libraries(probe_reflect PRIVATE sick_safetyscanners_base::sick_safetyscanners_base)
