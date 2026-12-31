add_executable(game_1_pose registration.cpp
    ${COMMON_DIR}/main.cpp ${COMMON_DIR}/geometry.cpp ${COMMON_DIR}/detector.cpp)
target_compile_features(game_1_pose PRIVATE cxx_std_17)
target_include_directories(game_1_pose PRIVATE ${COMMON_DIR} ${ORT_INCLUDE} ${OpenCV_INCLUDE_DIRS})
target_compile_definitions(game_1_pose PRIVATE GAME_ROOT="${PROJECT_SOURCE_DIR}" ROUTE="registration")
target_link_libraries(game_1_pose PRIVATE ${OpenCV_LIBS} realsense2::realsense2
    yaml-cpp nlohmann_json::nlohmann_json ${ORT_LIBRARY})
set_target_properties(game_1_pose PROPERTIES RUNTIME_OUTPUT_DIRECTORY "${PROJECT_BINARY_DIR}")
