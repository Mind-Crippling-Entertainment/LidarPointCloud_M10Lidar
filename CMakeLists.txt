cmake_minimum_required(VERSION 3.16)
project(M10LidarPointCloud VERSION 1.0.0 LANGUAGES C CXX)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Help CMake locate PCL when PCL_ROOT is set (standard on Windows PCL All-in-One installer)
if(DEFINED ENV{PCL_ROOT})
    list(APPEND CMAKE_PREFIX_PATH "$ENV{PCL_ROOT}" "$ENV{PCL_ROOT}/cmake")
endif()

find_package(Threads REQUIRED)
find_package(PCL CONFIG REQUIRED COMPONENTS common io visualization filters registration)

add_library(m10_core STATIC
    src/m10_protocol.cpp
    src/m10_protocol.hpp
    src/serial_port.cpp
    src/serial_port.hpp
    src/wifi_udp.cpp
    src/wifi_udp.hpp
    src/bno055_imu.cpp
    src/bno055_imu.hpp
    src/lidar_mapper.cpp
    src/lidar_mapper.hpp
)

target_include_directories(m10_core PUBLIC
    "${CMAKE_CURRENT_SOURCE_DIR}/src"
)

target_include_directories(m10_core SYSTEM PUBLIC
    ${PCL_INCLUDE_DIRS}
)

target_link_libraries(m10_core PUBLIC
    Threads::Threads
    pcl_common
    pcl_kdtree
    pcl_search
    pcl_filters
    pcl_registration
)

if(TARGET FLANN::FLANN)
    target_link_libraries(m10_core PUBLIC FLANN::FLANN)
endif()

if(WIN32)
    target_link_libraries(m10_core PUBLIC advapi32 ws2_32)
endif()

if(MSVC)
    target_compile_definitions(m10_core PUBLIC NOMINMAX _CRT_SECURE_NO_WARNINGS)
    target_compile_options(m10_core PRIVATE /W3 /bigobj)
else()
    target_compile_options(m10_core PRIVATE -Wall -Wextra)
endif()

if(WIN32)
    set(GUI_WINDOW_SRC src/gui_window_win32.cpp)
else()
    set(GUI_WINDOW_SRC src/gui_window_qt.cpp)
    find_package(VTK REQUIRED COMPONENTS GUISupportQt RenderingOpenGL2 InteractionStyle)
    find_package(Qt6 COMPONENTS Widgets QUIET)
    if(Qt6_FOUND)
        set(M10_QT_WIDGETS_TARGET Qt6::Widgets)
    else()
        find_package(Qt5 COMPONENTS Widgets REQUIRED)
        set(M10_QT_WIDGETS_TARGET Qt5::Widgets)
    endif()
endif()

add_executable(m10_lidar_viewer
    src/main.cpp
    ${GUI_WINDOW_SRC}
    src/gui_window.hpp
)

target_link_libraries(m10_lidar_viewer PRIVATE
    m10_core
    pcl_common
    pcl_io
    pcl_visualization
)

if(WIN32)
    target_link_libraries(m10_lidar_viewer PRIVATE
        comdlg32
        advapi32
    )
else()
    target_link_libraries(m10_lidar_viewer PRIVATE
        VTK::GUISupportQt
        ${M10_QT_WIDGETS_TARGET}
    )
endif()

if(MSVC)
    target_compile_definitions(m10_lidar_viewer PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    target_compile_options(m10_lidar_viewer PRIVATE /W3 /bigobj)
else()
    target_compile_options(m10_lidar_viewer PRIVATE -Wall -Wextra)
endif()

enable_testing()

add_executable(test_m10_protocol
    tests/test_m10_protocol.cpp
)

target_link_libraries(test_m10_protocol PRIVATE
    m10_core
    pcl_common
    pcl_io
)

if(MSVC)
    target_compile_definitions(test_m10_protocol PRIVATE NOMINMAX _CRT_SECURE_NO_WARNINGS)
    target_compile_options(test_m10_protocol PRIVATE /W3 /bigobj)
else()
    target_compile_options(test_m10_protocol PRIVATE -Wall -Wextra)
endif()

# Copy OpenNI2.dll next to executables on Windows if PCL's pcl_io.dll depends on it
if(WIN32)
    set(OPENNI2_DLL_CANDIDATES
        "$ENV{OPENNI2_REDIST64}/OpenNI2.dll"
        "C:/Program Files/OpenNI2/Redist/OpenNI2.dll"
    )
    foreach(dll_path IN LISTS OPENNI2_DLL_CANDIDATES)
        if(EXISTS "${dll_path}")
            foreach(target_name IN ITEMS m10_lidar_viewer test_m10_protocol)
                add_custom_command(TARGET ${target_name} POST_BUILD
                    COMMAND ${CMAKE_COMMAND} -E copy_if_different
                        "${dll_path}"
                        "$<TARGET_FILE_DIR:${target_name}>/OpenNI2.dll"
                )
            endforeach()
            break()
        endif()
    endforeach()
endif()

add_test(NAME M10ProtocolAndPcdTest COMMAND test_m10_protocol)
