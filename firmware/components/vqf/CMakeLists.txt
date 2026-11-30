idf_component_register(
    SRCS "vqf.cpp"
    INCLUDE_DIRS "."
)

# VQF requires C++17. Single precision matches the P4's fast FPU path.
target_compile_features(${COMPONENT_LIB} PUBLIC cxx_std_17)
target_compile_definitions(${COMPONENT_LIB} PUBLIC VQF_SINGLE_PRECISION)
