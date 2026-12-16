#pragma once

#include <catch2/catch_approx.hpp>

/// The tolerance the tests were written against, doctest's Approx (#300), as
/// near as Catch2 gives it: within 100 float epsilons of (1 + |value|), so
/// near 0 an absolute 1.2e-5. doctest took the larger magnitude of both sides,
/// so this is never looser. Catch::Approx's scale is 0, which makes
/// approx(0.0) exact.
inline Catch::Approx approx(double value) {
    return Catch::Approx(value).scale(1.0);
}
