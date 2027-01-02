# CMakeLists.txt for ANOFlow

target_include_directories(xr PUBLIC ${CMAKE_CURRENT_LIST_DIR})

file(GLOB MODULE_ANOFLOW_SRC
    "${CMAKE_CURRENT_LIST_DIR}/*.cpp"
    "${CMAKE_CURRENT_LIST_DIR}/*.c"
)

target_sources(xr PRIVATE ${MODULE_ANOFLOW_SRC})

if(BUILD_TESTING AND NOT CMAKE_CROSSCOMPILING)
    include(CTest)
    add_subdirectory(tests)
endif()
