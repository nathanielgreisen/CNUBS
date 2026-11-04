add_executable(cnubs_tests test_main.cpp)
target_link_libraries(cnubs_tests PRIVATE cnubs::editor)

add_test(NAME cnubs_automated_tests COMMAND cnubs_tests)

add_executable(cnubs_heading_tests test_heading.cpp)
target_link_libraries(cnubs_heading_tests PRIVATE cnubs::editor)
add_test(NAME cnubs_heading_tests COMMAND cnubs_heading_tests)
