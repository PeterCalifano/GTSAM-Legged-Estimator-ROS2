cmake_minimum_required(VERSION 3.16)
project(biped_legged_estimator LANGUAGES CXX)

set(CMAKE_CXX_STANDARD 20)
set(CMAKE_CXX_STANDARD_REQUIRED ON)
set(CMAKE_CXX_EXTENSIONS OFF)

find_package(ament_cmake REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(pinocchio REQUIRED)

set(BIPED_ESTIMATOR_WARNINGS -Wall -Wextra -Werror)

add_library(biped_estimator_core SHARED src/estimator_core.cpp)
target_include_directories(biped_estimator_core PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(biped_estimator_core PUBLIC Eigen3::Eigen)
target_compile_options(biped_estimator_core PRIVATE ${BIPED_ESTIMATOR_WARNINGS})

add_library(biped_contacts_fk_frontend SHARED src/contacts_fk_frontend.cpp)
target_include_directories(biped_contacts_fk_frontend PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)
target_link_libraries(biped_contacts_fk_frontend PUBLIC Eigen3::Eigen pinocchio::pinocchio)
target_compile_options(biped_contacts_fk_frontend PRIVATE ${BIPED_ESTIMATOR_WARNINGS})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)

  ament_add_gtest(test_estimator_core test/test_estimator_core.cpp)
  target_link_libraries(test_estimator_core biped_estimator_core)
  target_compile_options(test_estimator_core PRIVATE ${BIPED_ESTIMATOR_WARNINGS})

  ament_add_gtest(test_contacts_fk_frontend test/test_contacts_fk_frontend.cpp)
  target_link_libraries(test_contacts_fk_frontend
    biped_contacts_fk_frontend biped_estimator_core
  )
  target_compile_options(test_contacts_fk_frontend PRIVATE ${BIPED_ESTIMATOR_WARNINGS})
endif()

install(DIRECTORY include/ DESTINATION include)
install(TARGETS biped_estimator_core biped_contacts_fk_frontend
  EXPORT ${PROJECT_NAME}Targets
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)
ament_export_include_directories(include)
ament_export_targets(${PROJECT_NAME}Targets HAS_LIBRARY_TARGET)
ament_export_dependencies(Eigen3 pinocchio)
ament_package()
