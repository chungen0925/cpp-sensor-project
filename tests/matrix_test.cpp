#include "sensor/matrix.hpp"

#include <gtest/gtest.h>

using sensor::Matrix;

TEST(Matrix, MultiplyChecksShapesAtCompileTime) {
    const Matrix<2, 3> a{1, 2, 3,
                         4, 5, 6};
    const Matrix<3, 2> b{7, 8,
                         9, 10,
                         11, 12};
    const Matrix<2, 2> expected{58, 64,
                                139, 154};
    EXPECT_EQ(a * b, expected);
    // a * a would not compile: (2x3) * (2x3) has mismatched inner dimensions.
}

TEST(Matrix, TransposeAndIdentity) {
    const Matrix<2, 3> a{1, 2, 3, 4, 5, 6};
    EXPECT_EQ(a.transposed().transposed(), a);
    EXPECT_EQ((Matrix<3, 2>{1, 4, 2, 5, 3, 6}), a.transposed());
    EXPECT_EQ((Matrix<2, 2>::identity() * Matrix<2, 2>{1, 2, 3, 4}), (Matrix<2, 2>{1, 2, 3, 4}));
}

TEST(Matrix, InverseRoundTrips) {
    // Zero on the leading diagonal: forces a pivot swap.
    const Matrix<3, 3> m{0, 2, 1,
                         1, 1, 0,
                         3, 0, 4};
    const auto inv = sensor::inverse(m);
    ASSERT_TRUE(inv.has_value());
    const auto product = m * *inv;
    for (std::size_t r = 0; r < 3; ++r)
        for (std::size_t c = 0; c < 3; ++c) EXPECT_NEAR(product(r, c), r == c ? 1.0 : 0.0, 1e-12);
}

TEST(Matrix, SingularInverseIsNullopt) {
    const Matrix<2, 2> singular{1, 2, 2, 4};
    EXPECT_FALSE(sensor::inverse(singular).has_value());
}

TEST(Matrix, WrongInitialiserCountThrows) {
    EXPECT_THROW((Matrix<2, 2>{1, 2, 3}), std::invalid_argument);
}
