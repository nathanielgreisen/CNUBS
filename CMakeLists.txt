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

# The motion library is independently buildable and has no editor/Qt dependencies.
include(CTest)
option(CNUBS_BUILD_VISUALIZER "Build the Qt desktop visualizer" ON)
add_subdirectory(motion)

# Editor documents, presentation settings, persistence and sample export.
add_library(cnubs_editor STATIC
    src/editor/SplineDocument.cpp
    src/editor/ProjectSerializer.cpp
    src/editor/ExportService.cpp
    src/editor/motion/QuarticCNUBS.cpp
    src/editor/motion/KnotGenerator.cpp
    src/editor/motion/ArcLengthTable.cpp
    src/editor/motion/HeadingProfile.cpp
    src/editor/motion/PathEditing.cpp
)
add_library(cnubs::editor ALIAS cnubs_editor)
target_include_directories(cnubs_editor PUBLIC ${CMAKE_CURRENT_SOURCE_DIR}/src)
target_link_libraries(cnubs_editor PUBLIC cnubs::motion)

if(BUILD_TESTING)
    add_subdirectory(tests)
endif()

# -----------------------------------------------------------------------------
# Qt 6 Desktop GUI Application
# -----------------------------------------------------------------------------
if(CNUBS_BUILD_VISUALIZER)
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
            # A relink restores the installed Qt load paths. Remove any runtime
            # files left by an older in-place deployment so its plugins cannot
            # load a second copy of Qt alongside the installed frameworks.
            add_custom_command(TARGET CNUBSPathEditor PRE_LINK
                COMMAND ${CMAKE_COMMAND} -E rm -rf
                    "$<TARGET_BUNDLE_DIR:CNUBSPathEditor>/Contents/Frameworks"
                    "$<TARGET_BUNDLE_DIR:CNUBSPathEditor>/Contents/PlugIns"
                    "$<TARGET_BUNDLE_DIR:CNUBSPathEditor>/Contents/Resources/qt.conf"
                    "$<TARGET_BUNDLE_DIR:CNUBSPathEditor>/Contents/_CodeSignature"
                VERBATIM
            )
        elseif(WIN32)
            add_executable(CNUBSPathEditor WIN32 ${GUI_SOURCES})
        else()
            add_executable(CNUBSPathEditor ${GUI_SOURCES})
        endif()

        target_include_directories(CNUBSPathEditor PRIVATE
            ${CMAKE_CURRENT_SOURCE_DIR}/src
            ${CMAKE_CURRENT_SOURCE_DIR}/src/gui
        )

        target_link_libraries(CNUBSPathEditor PRIVATE
            cnubs::editor
            Qt6::Widgets
            Qt6::Core
            Qt6::Gui
        )

        if(BUILD_TESTING)
            add_executable(cnubs_heading_ui_tests
                tests/test_heading_ui.cpp
                src/gui/HeadingPanel.hpp src/gui/HeadingPanel.cpp
                src/gui/InspectorPanel.hpp src/gui/InspectorPanel.cpp
                src/gui/ExportDialog.hpp src/gui/ExportDialog.cpp
            )
            target_include_directories(cnubs_heading_ui_tests PRIVATE ${CMAKE_CURRENT_SOURCE_DIR}/src)
            target_link_libraries(cnubs_heading_ui_tests PRIVATE cnubs::editor Qt6::Widgets)
            add_test(NAME cnubs_heading_ui_tests COMMAND cnubs_heading_ui_tests)
            # Prefer a headless plugin actually present in this Qt installation. The
            # Windows vcpkg build provides minimal but does not always build offscreen.
            if(TARGET Qt6::QMinimalIntegrationPlugin)
                set_tests_properties(cnubs_heading_ui_tests PROPERTIES ENVIRONMENT
                    "QT_QPA_PLATFORM=minimal;QT_QPA_PLATFORM_PLUGIN_PATH=$<TARGET_FILE_DIR:Qt6::QMinimalIntegrationPlugin>")
            else()
                set_tests_properties(cnubs_heading_ui_tests PROPERTIES ENVIRONMENT "QT_QPA_PLATFORM=offscreen")
            endif()
            set_tests_properties(cnubs_heading_ui_tests PROPERTIES TIMEOUT 30)
        endif()

        if(APPLE)
            if(BUILD_TESTING)
                add_executable(cnubs_mac_accessibility_tests tests/test_mac_accessibility.mm src/gui/MacAccessibility.mm)
                target_link_libraries(cnubs_mac_accessibility_tests PRIVATE Qt6::Widgets)
                add_test(NAME cnubs_mac_accessibility_tests COMMAND cnubs_mac_accessibility_tests)
            endif()
            add_custom_target(bundle_dmg
                COMMAND "${CMAKE_CURRENT_SOURCE_DIR}/scripts/deploy_mac.command"
                    "${CMAKE_BINARY_DIR}" "$<CONFIG>"
                DEPENDS CNUBSPathEditor
                WORKING_DIRECTORY "${CMAKE_CURRENT_SOURCE_DIR}"
                COMMENT "Deploying standalone macOS application bundle and creating DMG"
            )
        endif()
    else()
        message(STATUS "Qt 6 not found in default search paths.")
        message(STATUS "To build the GUI application, install Qt 6 (e.g., 'brew install qt' on macOS or via Qt Installer on Windows) and set CMAKE_PREFIX_PATH.")
        message(STATUS "For vcpkg, configure a fresh build with -DCMAKE_TOOLCHAIN_FILE=<vcpkg-root>/scripts/buildsystems/vcpkg.cmake -DVCPKG_TARGET_TRIPLET=x64-windows.")
        message(STATUS "Building the reusable motion and editor libraries without the GUI.")
    endif()

endif() # CNUBS_BUILD_VISUALIZER
