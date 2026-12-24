cmake_minimum_required(VERSION 3.21...3.29)
project(CloudApp LANGUAGES CXX)

if(NOT WIN32 OR NOT MSVC OR NOT CMAKE_SIZEOF_VOID_P EQUAL 8)
    message(FATAL_ERROR "CloudApp requires Windows and the MSVC x64 toolchain.")
endif()

set(GALAXY_SDK_DIR "D:/GalaxySDK/Development/C++ SDK" CACHE PATH "Galaxy C++ SDK root")
set(ROBOT_SDK_DIR "${CMAKE_CURRENT_SOURCE_DIR}" CACHE PATH "RobotSDK root (include, lib and DLL)")
set(JSON_INCLUDE_DIR "${CMAKE_CURRENT_SOURCE_DIR}/json-develop/include" CACHE PATH "Directory containing nlohmann/json.hpp")
foreach(file IN ITEMS
        "${GALAXY_SDK_DIR}/inc/GalaxyIncludes.h"
        "${GALAXY_SDK_DIR}/lib/x64/GxIAPICPPEx.lib"
        "${ROBOT_SDK_DIR}/include/RobotSDK.h"
        "${ROBOT_SDK_DIR}/lib/RobotSDK.lib"
        "${ROBOT_SDK_DIR}/RobotSDK.dll"
        "${ROBOT_SDK_DIR}/LicenceManager.dll"
        "${JSON_INCLUDE_DIR}/nlohmann/json.hpp")
    if(NOT EXISTS "${file}")
        message(FATAL_ERROR "Missing CloudApp dependency: ${file}")
    endif()
endforeach()

find_package(Qt6 REQUIRED COMPONENTS Core Gui Widgets SerialPort Network OpenGL OpenGLWidgets Concurrent)
find_package(OpenCV 4 REQUIRED COMPONENTS world)
# Resolve Qt-enabled VTK before the PCL installer can select its bundled VTK.
find_package(VTK 9.1 REQUIRED COMPONENTS GUISupportQt RenderingOpenGL2 InteractionStyle)
# PCL 1.12 resets its policy version to 3.10 and uses the FindBoost module.
set(CMAKE_POLICY_DEFAULT_CMP0144 NEW)
set(CMAKE_POLICY_DEFAULT_CMP0167 OLD)
find_package(PCL 1.12 REQUIRED COMPONENTS common io filters features search sample_consensus segmentation visualization)

# The Windows PCL 1.12 bundle appends a malformed Boost macro and forces
# /arch:AVX2 on consumers. Keep the application's original /arch:AVX setting.
get_property(imported_targets DIRECTORY PROPERTY IMPORTED_TARGETS)
foreach(component IN LISTS imported_targets)
    if(component MATCHES "^pcl_")
        get_property(defs TARGET ${component} PROPERTY INTERFACE_COMPILE_DEFINITIONS)
        list(FILTER defs EXCLUDE REGEX "^BOOST_ALL_NO_LIB-D")
        set_property(TARGET ${component} PROPERTY INTERFACE_COMPILE_DEFINITIONS "${defs}")
        get_property(opts TARGET ${component} PROPERTY INTERFACE_COMPILE_OPTIONS)
        list(FILTER opts EXCLUDE REGEX "/arch:AVX2")
        set_property(TARGET ${component} PROPERTY INTERFACE_COMPILE_OPTIONS "${opts}")
    endif()
endforeach()

add_executable(CloudApp WIN32
    main.cpp
    opencvset.cpp opencvset.h opencvset.ui
    delectseam.cpp delectseam.h delectseam.ui
    src/cloud_selve.cpp include/cloud_selve.h include/cloud_selve_global.h
    include/laser_centerline.h
    src/imagewriter.cpp include/imagewriter.h include/imageframe.h
    src/importreconstructiondialog.cpp include/importreconstructiondialog.h
    src/pointcloudreconstructionservice.cpp include/pointcloudreconstructionservice.h
    include/reconstructionrequest.h
    src/weld_search.cpp include/weld_search.h include/weld_search_global.h
)
set_target_properties(CloudApp PROPERTIES
    AUTOMOC ON AUTOUIC ON
    # Keep generated UI headers ahead of any qmake output in the source tree.
    AUTOGEN_USE_SYSTEM_INCLUDE OFF
    CXX_STANDARD 17 CXX_STANDARD_REQUIRED ON CXX_EXTENSIONS OFF
    VS_DEBUGGER_WORKING_DIRECTORY "$<TARGET_FILE_DIR:CloudApp>"
)
target_compile_definitions(CloudApp PRIVATE CLOUD_SELVE_STATIC WELD_SEARCH_STATIC)
target_compile_options(CloudApp PRIVATE /arch:AVX /utf-8 /bigobj)
if(CMAKE_GENERATOR MATCHES "Visual Studio")
    target_compile_options(CloudApp PRIVATE /MP4)
endif()
target_include_directories(CloudApp PRIVATE
    "${CMAKE_CURRENT_SOURCE_DIR}" "${CMAKE_CURRENT_SOURCE_DIR}/include"
    "${ROBOT_SDK_DIR}/include" "${JSON_INCLUDE_DIR}"
)
target_include_directories(CloudApp SYSTEM PRIVATE "${GALAXY_SDK_DIR}/inc")
target_link_libraries(CloudApp PRIVATE
    Qt6::Core Qt6::Gui Qt6::Widgets Qt6::SerialPort Qt6::Network
    Qt6::OpenGL Qt6::OpenGLWidgets Qt6::Concurrent
    opencv_world ${PCL_LIBRARIES}
    VTK::GUISupportQt VTK::RenderingOpenGL2 VTK::InteractionStyle
    "${GALAXY_SDK_DIR}/lib/x64/GxIAPICPPEx.lib"
    "${ROBOT_SDK_DIR}/lib/RobotSDK.lib"
)
vtk_module_autoinit(TARGETS CloudApp MODULES VTK::GUISupportQt VTK::RenderingOpenGL2 VTK::InteractionStyle)

add_custom_command(TARGET CloudApp POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different
            "${ROBOT_SDK_DIR}/RobotSDK.dll" "${ROBOT_SDK_DIR}/LicenceManager.dll"
            "$<TARGET_FILE:opencv_world>" "$<TARGET_FILE_DIR:CloudApp>"
    COMMAND "${CMAKE_COMMAND}" "-DVTK_BIN=$<TARGET_FILE_DIR:VTK::GUISupportQt>"
            "-DDEST=$<TARGET_FILE_DIR:CloudApp>" -P "${CMAKE_CURRENT_SOURCE_DIR}/cmake/CopyVtk.cmake"
    COMMAND Qt6::windeployqt --no-translations --no-compiler-runtime "$<TARGET_FILE:CloudApp>"
    VERBATIM
)

# 按需生成离线回归工具，不影响 CloudApp 的默认构建和部署。
add_executable(SeamCheck EXCLUDE_FROM_ALL tests/seam_check.cpp src/weld_search.cpp
    tests/seam_selection_check.cpp delectseam.cpp delectseam.h delectseam.ui)
set_target_properties(SeamCheck PROPERTIES AUTOMOC ON AUTOUIC ON AUTOGEN_USE_SYSTEM_INCLUDE OFF)
target_compile_features(SeamCheck PRIVATE cxx_std_17)
add_custom_command(TARGET SeamCheck POST_BUILD
    COMMAND "${CMAKE_COMMAND}" -E make_directory "$<TARGET_FILE_DIR:SeamCheck>/platforms"
    COMMAND "${CMAKE_COMMAND}" -E copy_if_different "$<TARGET_FILE:Qt6::QOffscreenIntegrationPlugin>"
            "$<TARGET_FILE_DIR:SeamCheck>/platforms"
    VERBATIM)
target_compile_definitions(SeamCheck PRIVATE WELD_SEARCH_STATIC)
target_compile_options(SeamCheck PRIVATE /arch:AVX /utf-8 /bigobj /MP3)
target_include_directories(SeamCheck PRIVATE "${CMAKE_CURRENT_SOURCE_DIR}" include "${JSON_INCLUDE_DIR}")
target_link_libraries(SeamCheck PRIVATE Qt6::Widgets ${PCL_LIBRARIES}
    VTK::GUISupportQt VTK::RenderingOpenGL2 VTK::InteractionStyle)

# 三维预处理与拓扑模块只编译一次，界面和离线检查使用相同实现。
add_library(RibGeometry STATIC src/rib_scene.cpp src/rib_surface.cpp src/rib_arcs.cpp src/arc_projection.cpp src/rib_topology.cpp src/rib_continuity.cpp src/rib_jobs.cpp src/rib_sequence.cpp src/rib_alignment.cpp include/rib_topology.h)
target_compile_features(RibGeometry PUBLIC cxx_std_17)
target_compile_definitions(RibGeometry PUBLIC WELD_SEARCH_STATIC)
target_compile_options(RibGeometry PRIVATE /arch:AVX /utf-8 /bigobj /MP3)
target_include_directories(RibGeometry PUBLIC include "${JSON_INCLUDE_DIR}")
target_link_libraries(RibGeometry PUBLIC Qt6::Core ${PCL_LIBRARIES}
    VTK::GUISupportQt VTK::RenderingOpenGL2 VTK::InteractionStyle)
target_link_libraries(CloudApp PRIVATE RibGeometry)
target_link_libraries(SeamCheck PRIVATE RibGeometry)
