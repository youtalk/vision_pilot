find_package(OpenCV REQUIRED)
find_package(GTest REQUIRED)

add_executable(test_planning
        test_planning.cpp
)

#add_executable(test_longitudinal_planning
#        test_longitudinal_planning.cpp
#)
#
#add_executable(test_lateral_planning
#        test_lateral_planning.cpp
#)

target_link_libraries(test_planning
        PRIVATE
        planning
        ${OpenCV_LIBS}
)

#target_link_libraries(test_longitudinal_planning
#        PRIVATE
#            planning
#            ${OpenCV_LIBS}
#)
#
#target_link_libraries(test_lateral_planning
#        PRIVATE
#        planning
#        ${OpenCV_LIBS}
#)

add_executable(test_planning_unit
        test_longitudinal_idm.cpp
        test_stop_latch.cpp
)

target_link_libraries(test_planning_unit
        PRIVATE
        planning
        GTest::gtest
        GTest::gtest_main
)
