# Use wrapper function at this level to avoid code duplication
add_library_wrapper(AspAlgorithms "${ASP_ALGORITHMS_SRC_FILES}" "${ASP_ALGORITHMS_TEST_FILES}"
    "${ASP_ALGORITHMS_LIB_DEPENDENCIES}")
