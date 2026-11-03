cmake_minimum_required(VERSION 3.20)
project(CNUBSPathEditor VERSION 1.0.0 LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

# Enable compiler warnings
if(MSVC)
    add_compile_options(/W4 /permissive- /utf-8)
else()
    add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# -----------------------------------------------------------------------------
# Core Spline Library (Decoupled from Qt for embedded/robotics reusability)
# -----------------------------------------------------------------------------
add_library(cnubs_core STATIC
    src/core/Vec2.hpp
    src/core/QuarticCNUBS.hpp
    src/core/QuarticCNUBS.cpp
    src/core/KnotGenerator.hpp
    src/core/KnotGenerator.cpp
    src/core/ArcLengthTable.hpp
    src/core/ArcLengthTable.cpp
    src/core/SplineData.hpp
    src/core/HeadingProfile.hpp
    src/core/HeadingProfile.cpp
    src/core/SplineDocument.hpp
    src/core/SplineDocument.cpp
    src/core/ProjectSerializer.hpp
    src/core/ProjectSerializer.cpp
    src/core/ExportService.hpp
    src/core/ExportService.cpp
    src/core/FieldTransform.hpp
)

target_include_directories(cnubs_core PUBLIC
    ${CMAKE_CURRENT_SOURCE_DIR}/src/core
)

# -----------------------------------------------------------------------------
# Automated Test Suite
# -----------------------------------------------------------------------------
enable_testing()
add_subdirectory(tests)

# -----------------------------------------------------------------------------
# Qt 6 Desktop GUI Application
# -----------------------------------------------------------------------------
find_package(Qt6 COMPONENTS Widgets Core Gui QUIET)

if(Qt6_FOUND)
    message(STATUS "Qt 6 found: enabling GUI target 'CNUBSPathEditor'")

    set(CMAKE_AUTOMOC ON)
    set(CMAKE_AUTORCC ON)
    set(CMAKE_AUTOUIC ON)

    set(GUI_SOURCES
        src/gui/UndoCommands.hpp
        src/gui/ControlPointItem.hpp
        src/gui/ControlPointItem.cpp
        src/gui/SplinePathItem.hpp
        src/gui/SplinePathItem.cpp
        src/gui/InspectorMarkerItem.hpp
        src/gui/InspectorMarkerItem.cpp
        src/gui/FieldBackgroundItem.hpp
        src/gui/FieldBackgroundItem.cpp
        src/gui/FieldScene.hpp
        src/gui/FieldScene.cpp
        src/gui/FieldView.hpp
        src/gui/FieldView.cpp
        src/gui/SplineListPanel.hpp
        src/gui/SplineListPanel.cpp
        src/gui/ControlPointPanel.hpp
        src/gui/ControlPointPanel.cpp
        src/gui/KnotPanel.hpp
        src/gui/KnotPanel.cpp
        src/gui/InspectorPanel.hpp
        src/gui/InspectorPanel.cpp
        src/gui/HeadingPanel.hpp
        src/gui/HeadingPanel.cpp
        src/gui/ExportDialog.hpp
        src/gui/ExportDialog.cpp
        src/gui/MainWindow.hpp
        src/gui/MainWindow.cpp
        src/main.cpp
        resources/resources.qrc
    )

    if(APPLE)
        enable_language(OBJCXX)
        set(CMAKE_OBJCXX_STANDARD 20)
        set(CMAKE_OBJCXX_STANDARD_REQUIRED ON)
        list(APPEND GUI_SOURCES src/gui/MacAccessibility.mm)
        set(BUNDLE_RESOURCES
            resources/field_background.png
            resources/field_background.jpg
        )
        set_source_files_properties(${BUNDLE_RESOURCES} PROPERTIES
            MACOSX_PACKAGE_LOCATION Resources
        )
        list(APPEND GUI_SOURCES ${BUNDLE_RESOURCES})

        add_executable(CNUBSPathEditor MACOSX_BUNDLE ${GUI_SOURCES})
        set_target_properties(CNUBSPathEditor PROPERTIES
            MACOSX_BUNDLE_BUNDLE_NAME "CNUBS Path Editor"
            MACOSX_BUNDLE_GUI_IDENTIFIER "com.robotics.cnubspatheditor"
            MACOSX_BUNDLE_SHORT_VERSION_STRING "1.0.0"
        )
    elseif(WIN32)
        add_executable(CNUBSPathEditor WIN32 ${GUI_SOURCES})
    else()
        add_executable(CNUBSPathEditor ${GUI_SOURCES})
    endif()

    target_include_directories(CNUBSPathEditor PRIVATE
        ${CMAKE_CURRENT_SOURCE_DIR}/src
        ${CMAKE_CURRENT_SOURCE_DIR}/src/core
        ${CMAKE_CURRENT_SOURCE_DIR}/src/gui
    )

    target_link_libraries(CNUBSPathEditor PRIVATE
        cnubs_core
        Qt6::Widgets
        Qt6::Core
        Qt6::Gui
    )

    add_executable(cnubs_heading_ui_tests
        tests/test_heading_ui.cpp
        src/gui/HeadingPanel.hpp src/gui/HeadingPanel.cpp
        src/gui/InspectorPanel.hpp src/gui/InspectorPanel.cpp
        src/gui/ExportDialog.hpp src/gui/ExportDialog.cpp
    )
    target_include_directories(cnubs_heading_ui_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
    target_link_libraries(cnubs_heading_ui_tests PRIVATE cnubs_core Qt6::Widgets)
    add_test(NAME cnubs_heading_ui_tests COMMAND cnubs_heading_ui_tests)
    set_tests_properties(cnubs_heading_ui_tests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")

    if(APPLE)
        add_executable(cnubs_mac_accessibility_tests tests/test_mac_accessibility.mm src/gui/MacAccessibility.mm)
        target_link_libraries(cnubs_mac_accessibility_tests PRIVATE Qt6::Widgets)
        add_test(NAME cnubs_mac_accessibility_tests COMMAND cnubs_mac_accessibility_tests)
        add_custom_target(bundle_dmg
            COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/scripts/deploy_mac.command"
            DEPENDS CNUBSPathEditor
            WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
            COMMENT "Deploying standalone macOS application bundle and creating DMG"
        )
    endif()
else()
    message(STATUS "Qt 6 not found in default search paths.")
    message(STATUS "To build the GUI application, install Qt 6 (e.g., 'brew install qt' on macOS or via Qt Installer on Windows) and set CMAKE_PREFIX_PATH.")
    message(STATUS "For vcpkg, configure a fresh build with -DCMAKE_TOOLCHAIN_FILE=<vcpkg-root>/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows.")
    message(STATUS "Automated tests target 'cnubs_tests' will still be built and run.")
endif()
