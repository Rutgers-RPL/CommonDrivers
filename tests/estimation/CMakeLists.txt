target_sources(common_drivers_tests PRIVATE
  "baro_altitude_test.cpp"
  "vertical_estimator_test.cpp"
)
target_compile_definitions(common_drivers_tests PRIVATE
  ESTIMATOR_VECTORS_CSV="${CMAKE_CURRENT_SOURCE_DIR}/data/estimator_vectors.csv"
)
