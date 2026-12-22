// test_fuzz_nosimd: test_fuzz.cpp under this target's define (CMakeLists.txt).
// A source of its own so that each build is one lint test (cmake/Lint.cmake).
// Including a .cpp is the point here:
// NOLINTNEXTLINE(bugprone-suspicious-include)
#include "test_fuzz.cpp"
