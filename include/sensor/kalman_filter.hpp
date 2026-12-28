#pragma once

#include "sensor/matrix.hpp"

#include <cstddef>
#include <optional>

namespace sensor {

// Linear Kalman filter, generic over state size NX and measurement size NZ.
//
// The update is split in two steps: innovate() and correct(). That lets
// the caller check a measurement (outlier gate, drift statistics) *before*
// it is allowed to change the state.
template <std::size_t NX, std::size_t NZ>
class KalmanFilter {
public:
    using State = Matrix<NX, 1>;
    using StateCov = Matrix<NX, NX>;
    using Meas = Matrix<NZ, 1>;
    using MeasCov = Matrix<NZ, NZ>;
    using MeasModel = Matrix<NZ, NX>;

    struct Innovation {
        Meas residual;         // y = z - H x
        MeasCov covariance;    // S = H P H^T + R
        MeasCov covariance_inv;
        double nis{};          // y^T S^-1 y  ~ chi-square(NZ) when the filter is consistent
    };

    KalmanFilter(const State& x0, const StateCov& p0, const MeasModel& h, const MeasCov& r)
        : x_(x0), p_(p0), h_(h), r_(r) {}

    void predict(const StateCov& f, const StateCov& q) {
        x_ = f * x_;
        p_ = f * p_ * f.transposed() + q;
    }

    [[nodiscard]] std::optional<Innovation> innovate(const Meas& z) const {
        const Meas y = z - h_ * x_;
        const MeasCov s = h_ * p_ * h_.transposed() + r_;
        const auto s_inv = inverse(s);
        if (!s_inv) return std::nullopt;
        const double nis = (y.transposed() * *s_inv * y)(0, 0);
        return Innovation{y, s, *s_inv, nis};
    }

    void correct(const Innovation& inn) {
        const Matrix<NX, NZ> k = p_ * h_.transposed() * inn.covariance_inv;
        x_ += k * inn.residual;
        // Joseph form: keeps P symmetric and positive semi-definite despite rounding.
        const StateCov i_kh = StateCov::identity() - k * h_;
        p_ = i_kh * p_ * i_kh.transposed() + k * r_ * k.transposed();
    }

    void reset(const State& x, const StateCov& p) {
        x_ = x;
        p_ = p;
    }

    [[nodiscard]] const State& state() const noexcept { return x_; }
    [[nodiscard]] const StateCov& covariance() const noexcept { return p_; }

private:
    State x_;
    StateCov p_;
    MeasModel h_;
    MeasCov r_;
};

} // namespace sensor
