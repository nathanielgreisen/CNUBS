add_executable(cnubs_tests test_main.cpp)
target_link_libraries(cnubs_tests PRIVATE cnubs_core)

add_test(NAME cnubs_automated_tests COMMAND cnubs_tests)
