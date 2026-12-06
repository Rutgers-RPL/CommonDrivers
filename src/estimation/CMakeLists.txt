target_sources(common_drivers PRIVATE
  "baro_altitude.cpp"
  "vertical_estimator.cpp"
)

# The flight computers only have single-precision floating point
set_source_files_properties(
  "baro_altitude.cpp"
  "vertical_estimator.cpp"
  TARGET_DIRECTORY common_drivers
  PROPERTIES COMPILE_OPTIONS "-Wdouble-promotion;-Werror=double-promotion"
)
