find_package(OpenMP REQUIRED)
if(NOT TARGET OpenMP::OpenMP_CXX)
  find_package(Threads REQUIRED)
  add_library(OpenMP::OpenMP_CXX IMPORTED INTERFACE)
  set_property(TARGET OpenMP::OpenMP_CXX PROPERTY INTERFACE_COMPILE_OPTIONS ${OpenMP_CXX_FLAGS})
  # Only works if the same flag is passed to the linker; use CMake 3.9+ otherwise (Intel, AppleClang)
  set_property(TARGET OpenMP::OpenMP_CXX PROPERTY INTERFACE_LINK_LIBRARIES ${OpenMP_CXX_FLAGS} Threads::Threads)
endif()

find_package(
  tesseract REQUIRED
  COMPONENTS collision
             collision_bullet
             collision_fcl
             scene_graph)
find_package(Eigen3 REQUIRED)

find_gtest()

macro(add_gtest test_name test_file)
  add_executable(${test_name} ${test_file})
  target_link_libraries(
    ${test_name}
    PRIVATE GTest::GTest
            GTest::Main
            ${PROJECT_NAME}_test_suite
            ${PROJECT_NAME}_coal
            tesseract::collision
            tesseract::collision_bullet
            tesseract::collision_fcl
            tesseract::geometry
            tesseract::scene_graph
            OpenMP::OpenMP_CXX
            Eigen3::Eigen
            ${Boost_LIBRARIES}
            octomap
            octomath
            ${LIBFCL_LIBRARIES})
  target_compile_options(${test_name} PRIVATE ${TESSERACT_COMPILE_OPTIONS_PRIVATE} ${TESSERACT_COMPILE_OPTIONS_PUBLIC})
  target_compile_definitions(${test_name} PRIVATE ${TESSERACT_COMPILE_DEFINITIONS_PUBLIC})
  target_cxx_version(${test_name} PRIVATE VERSION ${TESSERACT_CXX_VERSION})
  target_clang_tidy(${test_name} ENABLE ${TESSERACT_ENABLE_CLANG_TIDY})
  target_code_coverage(
    ${test_name}
    PRIVATE
    ALL
    EXCLUDE ${COVERAGE_EXCLUDE}
    ENABLE ${TESSERACT_ENABLE_CODE_COVERAGE})
  add_gtest_discover_tests(${test_name})
  add_dependencies(
    ${test_name}
    ${PROJECT_NAME}_test_suite
    ${PROJECT_NAME}_coal
    tesseract::collision
    tesseract::collision_bullet
    tesseract::collision_fcl)
endmacro()

add_gtest(${PROJECT_NAME}_box_sphere_unit collision_box_sphere_unit.cpp)
add_gtest(${PROJECT_NAME}_box_cylinder_unit collision_box_cylinder_unit.cpp)
add_gtest(${PROJECT_NAME}_box_cone_unit collision_box_cone_unit.cpp)
add_gtest(${PROJECT_NAME}_box_box_unit collision_box_box_unit.cpp)
add_gtest(${PROJECT_NAME}_box_capsule_unit collision_box_capsule_unit.cpp)
add_gtest(${PROJECT_NAME}_large_dataset_unit collision_large_dataset_unit.cpp)
add_gtest(${PROJECT_NAME}_sphere_sphere_unit collision_sphere_sphere_unit.cpp)
add_gtest(${PROJECT_NAME}_mesh_mesh_unit collision_mesh_mesh_unit.cpp)
add_gtest(${PROJECT_NAME}_multi_threaded_unit collision_multi_threaded_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_sphere_unit collision_octomap_sphere_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_mesh_unit collision_octomap_mesh_unit.cpp)
add_gtest(${PROJECT_NAME}_clone_unit collision_clone_unit.cpp)
add_gtest(${PROJECT_NAME}_box_box_cast_unit collision_box_box_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_compound_compound_unit collision_compound_compound_unit.cpp)
add_gtest(${PROJECT_NAME}_compound_mesh_sphere_unit collision_compound_mesh_sphere_unit.cpp)
add_gtest(${PROJECT_NAME}_compound_mesh_cast_shape_id_unit collision_compound_mesh_cast_shape_id_unit.cpp)
add_gtest(${PROJECT_NAME}_sphere_sphere_cast_unit collision_sphere_sphere_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_multi_shape_cast_unit collision_multi_shape_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_octomap_unit collision_octomap_octomap_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_usage_unit collision_octomap_usage_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_cast_unit collision_octomap_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_cast_static_update_unit collision_octomap_cast_static_update_unit.cpp)
add_gtest(${PROJECT_NAME}_octomap_subshape_id_unit collision_octomap_subshape_id_unit.cpp)
add_gtest(${PROJECT_NAME}_factory_unit contact_managers_factory_unit.cpp)
add_gtest(${PROJECT_NAME}_core_unit collision_core_unit.cpp)
add_gtest(${PROJECT_NAME}_config_unit contact_managers_config_unit.cpp)
add_gtest(${PROJECT_NAME}_get_objects_transform_unit get_collision_objects_transform_unit.cpp)

add_gtest(${PROJECT_NAME}_coal_casthullshape_unit coal/coal_casthullshape_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_casthullshape_behavior_unit coal/coal_casthullshape_behavior_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_cache_pair_unit coal/coal_cache_pair_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_active_default_unit coal/coal_active_default_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_collision_geometry_cache_unit coal/coal_collision_geometry_cache_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_utils_shape_conversion_unit coal/coal_utils_shape_conversion_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_collision_object_wrapper_unit coal/coal_collision_object_wrapper_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_vs_bullet_convex_cast_unit coal/coal_vs_bullet_convex_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_cast_octree_leaf_seed_unit coal/coal_cast_octree_leaf_seed_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_batched_transform_unit coal/coal_batched_transform_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_deferred_cast_shape_unit coal/coal_deferred_cast_shape_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_static_mesh_cast_unit coal/coal_static_mesh_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_plane_cast_unit coal/coal_plane_cast_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_plane_margin_unit coal/coal_plane_margin_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_active_uncast_mesh_unit coal/coal_active_uncast_mesh_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_d_arc_compensation_unit coal/coal_d_arc_compensation_unit.cpp)
target_link_libraries(${PROJECT_NAME}_coal_d_arc_compensation_unit PRIVATE ${PROJECT_NAME}_coal_factories)
add_gtest(${PROJECT_NAME}_coal_factory_schema_unit coal/coal_factory_schema_unit.cpp)
target_link_libraries(${PROJECT_NAME}_coal_factory_schema_unit PRIVATE ${PROJECT_NAME}_coal_factories)
add_gtest(${PROJECT_NAME}_coal_margin_on_add_unit coal/coal_margin_on_add_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_transform_overload_contract_unit coal/coal_transform_overload_contract_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_range_transform_unit coal/coal_range_transform_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_bulk_add_unit coal/coal_bulk_add_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_bulk_remove_unit coal/coal_bulk_remove_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_bulk_enabled_unit coal/coal_bulk_enabled_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_filter_group_removal_unit coal/coal_filter_group_removal_unit.cpp)
add_gtest(${PROJECT_NAME}_coal_cast_moving_pairs_unit coal/coal_cast_moving_pairs_unit.cpp)
target_link_libraries(${PROJECT_NAME}_coal_cast_moving_pairs_unit PRIVATE ${PROJECT_NAME}_coal_factories)
add_gtest(${PROJECT_NAME}_cast_disable_during_sweep_unit collision_cast_disable_during_sweep_unit.cpp)
add_gtest(${PROJECT_NAME}_cast_scenario_unit collision_cast_scenario_unit.cpp)
add_gtest(${PROJECT_NAME}_cast_static_broadphase_unit collision_cast_static_broadphase_unit.cpp)

add_gtest(${PROJECT_NAME}_cast_cctype_unit collision_cast_cctype_unit.cpp)

add_gtest(${PROJECT_NAME}_factory_static_unit contact_managers_factory_static_unit.cpp)
target_link_libraries(${PROJECT_NAME}_factory_static_unit PRIVATE ${PROJECT_NAME}_coal_factories)
