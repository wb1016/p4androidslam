idf_component_register(
    INCLUDE_DIRS "."
    REQUIRES vqf
)

target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
