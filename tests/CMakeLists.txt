add_executable(snl_tests test_library.cpp)
target_link_libraries(snl_tests PRIVATE simple_navigation::all)
add_test(NAME snl_tests COMMAND snl_tests)
