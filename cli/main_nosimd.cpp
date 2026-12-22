// bgspprc-solve-nosimd: main.cpp under this target's defines (CMakeLists.txt).
// A source of its own so that each CLI build is one lint test (cmake/Lint.cmake).
// Including a .cpp is the point here:
// NOLINTNEXTLINE(bugprone-suspicious-include)
#include "main.cpp"
