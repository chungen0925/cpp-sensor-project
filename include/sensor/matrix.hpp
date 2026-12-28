#pragma once

#include <algorithm>
#include <array>
#include <cmath>
#include <cstddef>
#include <functional>
#include <initializer_list>
#include <optional>
#include <stdexcept>
#include <utility>

namespace sensor {

// Fixed-size, stack-allocated, row-major matrix. Dimensions are template
// parameters, so a shape mismatch such as (2x3) * (2x3) does not compile.
// No heap allocation: suitable for a real-time loop.
template <std::size_t R, std::size_t C>
class Matrix {
    static_assert(R > 0 && C > 0, "Matrix dimensions must be positive");

public:
    static constexpr std::size_t rows = R;
    static constexpr std::size_t cols = C;

    constexpr Matrix() = default;

    // Row-major: Matrix<2, 2>{1, 2,
    //                         3, 4}
    constexpr Matrix(std::initializer_list<double> values) {
        if (values.size() != R * C) {
            throw std::invalid_argument("Matrix: wrong number of initialisers");
        }
        std::copy(values.begin(), values.end(), data_.begin());
    }

    [[nodiscard]] static constexpr Matrix identity() requires(R == C) {
        Matrix m;
        for (std::size_t i = 0; i < R; ++i) m(i, i) = 1.0;
        return m;
    }

    [[nodiscard]] static constexpr Matrix diagonal(std::initializer_list<double> diag) requires(R == C) {
        if (diag.size() != R) throw std::invalid_argument("Matrix::diagonal: wrong size");
        Matrix m;
        std::size_t i = 0;
        for (double v : diag) { m(i, i) = v; ++i; }
        return m;
    }

    constexpr double& operator()(std::size_t r, std::size_t c) { return data_[r * C + c]; }
    constexpr double operator()(std::size_t r, std::size_t c) const { return data_[r * C + c]; }

    [[nodiscard]] constexpr Matrix<C, R> transposed() const {
        Matrix<C, R> t;
        for (std::size_t r = 0; r < R; ++r)
            for (std::size_t c = 0; c < C; ++c) t(c, r) = (*this)(r, c);
        return t;
    }

    constexpr Matrix& operator+=(const Matrix& o) {
        std::transform(data_.begin(), data_.end(), o.data_.begin(), data_.begin(), std::plus<>{});
        return *this;
    }
    constexpr Matrix& operator-=(const Matrix& o) {
        std::transform(data_.begin(), data_.end(), o.data_.begin(), data_.begin(), std::minus<>{});
        return *this;
    }
    constexpr Matrix& operator*=(double s) {
        std::for_each(data_.begin(), data_.end(), [s](double& v) { v *= s; });
        return *this;
    }

    friend constexpr Matrix operator+(Matrix a, const Matrix& b) { return a += b; }
    friend constexpr Matrix operator-(Matrix a, const Matrix& b) { return a -= b; }
    friend constexpr Matrix operator*(Matrix a, double s) { return a *= s; }
    friend constexpr Matrix operator*(double s, Matrix a) { return a *= s; }
    friend constexpr bool operator==(const Matrix&, const Matrix&) = default;

private:
    std::array<double, R * C> data_{};
};

// (R x K) * (K x C) -> (R x C). The inner dimension K is checked at compile time.
template <std::size_t R, std::size_t K, std::size_t C>
[[nodiscard]] constexpr Matrix<R, C> operator*(const Matrix<R, K>& a, const Matrix<K, C>& b) {
    Matrix<R, C> out;
    for (std::size_t r = 0; r < R; ++r)
        for (std::size_t c = 0; c < C; ++c) {
            double sum = 0.0;
            for (std::size_t k = 0; k < K; ++k) sum += a(r, k) * b(k, c);
            out(r, c) = sum;
        }
    return out;
}

// Gauss-Jordan elimination with partial pivoting. Returns nullopt when the
// matrix is (numerically) singular instead of producing infinities.
template <std::size_t N>
[[nodiscard]] std::optional<Matrix<N, N>> inverse(const Matrix<N, N>& m, double eps = 1e-12) {
    Matrix<N, N> a = m;
    auto inv = Matrix<N, N>::identity();

    for (std::size_t col = 0; col < N; ++col) {
        std::size_t pivot = col;
        for (std::size_t r = col + 1; r < N; ++r)
            if (std::abs(a(r, col)) > std::abs(a(pivot, col))) pivot = r;
        if (std::abs(a(pivot, col)) < eps) return std::nullopt;

        if (pivot != col) {
            for (std::size_t c = 0; c < N; ++c) {
                std::swap(a(pivot, c), a(col, c));
                std::swap(inv(pivot, c), inv(col, c));
            }
        }

        const double d = a(col, col);
        for (std::size_t c = 0; c < N; ++c) {
            a(col, c) /= d;
            inv(col, c) /= d;
        }

        for (std::size_t r = 0; r < N; ++r) {
            if (r == col) continue;
            const double f = a(r, col);
            if (f == 0.0) continue;
            for (std::size_t c = 0; c < N; ++c) {
                a(r, c) -= f * a(col, c);
                inv(r, c) -= f * inv(col, c);
            }
        }
    }
    return inv;
}

} // namespace sensor
