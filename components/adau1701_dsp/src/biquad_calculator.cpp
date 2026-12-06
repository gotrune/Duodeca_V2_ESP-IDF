#include "adau1701.hpp"

#include <algorithm>
#include <cmath>
#include <cstdint>

namespace dsproamp::dsp {

namespace {
constexpr double kPi = 3.14159265358979323846;
}  // namespace

BiquadCoeffs compute_biquad(const EqBandConfig &band, float sample_rate_hz) {
    if (band.state == EqState::Off || sample_rate_hz <= 0.0f) {
        return BiquadCoeffs{};
    }

    const double fs = static_cast<double>(sample_rate_hz);
    const double freq = std::clamp(static_cast<double>(band.freq), 10.0, fs * 0.49);
    const double q_val = std::max(static_cast<double>(band.Q), 0.05);
    const double s_val = std::max(static_cast<double>(band.S), 0.05);
    const double bw_val = std::max(static_cast<double>(band.bandwidth), 0.05);

    const double A = std::pow(10.0, static_cast<double>(band.boost) / 40.0);
    const double w0 = 2.0 * kPi * freq / fs;
    const double cos_w0 = std::cos(w0);
    const double sin_w0 = std::sin(w0);
    const double gain_lin = std::pow(10.0, static_cast<double>(band.gain) / 20.0);

    double b0 = 1.0;
    double b1 = 0.0;
    double b2 = 0.0;
    double a0 = 1.0;
    double a1 = 0.0;
    double a2 = 0.0;

    switch (band.filter_type) {
        case FilterType::Parametric:
        case FilterType::Peaking:
        default: {
            const double alpha = sin_w0 / (2.0 * q_val);
            a0 = 1.0 + alpha / A;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha / A;
            b0 = (1.0 + alpha * A) * gain_lin;
            b1 = (-2.0 * cos_w0) * gain_lin;
            b2 = (1.0 - alpha * A) * gain_lin;
            break;
        }

        case FilterType::LowShelf: {
            const double rad = std::max(0.0, (A + 1.0 / A) * (1.0 / s_val - 1.0) + 2.0);
            const double alpha = (sin_w0 / 2.0) * std::sqrt(rad);
            const double two_sqrt_a_alpha = 2.0 * std::sqrt(A) * alpha;
            a0 = (A + 1.0) + (A - 1.0) * cos_w0 + two_sqrt_a_alpha;
            a1 = -2.0 * ((A - 1.0) + (A + 1.0) * cos_w0);
            a2 = (A + 1.0) + (A - 1.0) * cos_w0 - two_sqrt_a_alpha;
            b0 = A * ((A + 1.0) - (A - 1.0) * cos_w0 + two_sqrt_a_alpha) * gain_lin;
            b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * cos_w0) * gain_lin;
            b2 = A * ((A + 1.0) - (A - 1.0) * cos_w0 - two_sqrt_a_alpha) * gain_lin;
            break;
        }

        case FilterType::HighShelf: {
            const double rad = std::max(0.0, (A + 1.0 / A) * (1.0 / s_val - 1.0) + 2.0);
            const double alpha = (sin_w0 / 2.0) * std::sqrt(rad);
            const double two_sqrt_a_alpha = 2.0 * std::sqrt(A) * alpha;
            a0 = (A + 1.0) - (A - 1.0) * cos_w0 + two_sqrt_a_alpha;
            a1 = 2.0 * ((A - 1.0) - (A + 1.0) * cos_w0);
            a2 = (A + 1.0) - (A - 1.0) * cos_w0 - two_sqrt_a_alpha;
            b0 = A * ((A + 1.0) + (A - 1.0) * cos_w0 + two_sqrt_a_alpha) * gain_lin;
            b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * cos_w0) * gain_lin;
            b2 = A * ((A + 1.0) + (A - 1.0) * cos_w0 - two_sqrt_a_alpha) * gain_lin;
            break;
        }

        case FilterType::Lowpass: {
            const double alpha = sin_w0 / (2.0 * q_val);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 - cos_w0) * (gain_lin / 2.0);
            b1 = (1.0 - cos_w0) * gain_lin;
            b2 = (1.0 - cos_w0) * (gain_lin / 2.0);
            break;
        }

        case FilterType::Highpass: {
            const double alpha = sin_w0 / (2.0 * q_val);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 + cos_w0) * (gain_lin / 2.0);
            b1 = -(1.0 + cos_w0) * gain_lin;
            b2 = (1.0 + cos_w0) * (gain_lin / 2.0);
            break;
        }

        case FilterType::Bandpass: {
            const double safe_sin = std::max(sin_w0, 1e-9);
            const double alpha = sin_w0 * std::sinh((std::log(2.0) / 2.0) * bw_val * w0 / safe_sin);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = alpha * gain_lin;
            b1 = 0.0;
            b2 = -alpha * gain_lin;
            break;
        }

        case FilterType::Bandstop: {
            const double safe_sin = std::max(sin_w0, 1e-9);
            const double alpha = sin_w0 * std::sinh((std::log(2.0) / 2.0) * bw_val * w0 / safe_sin);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = gain_lin;
            b1 = -2.0 * cos_w0 * gain_lin;
            b2 = gain_lin;
            break;
        }

        case FilterType::ButterworthLowpass: {
            // ADAU1701 / SigmaStudio : Q = 1/sqrt(2) -> alpha = sin(w0) / (2*Q) = sin(w0) / sqrt(2)
            const double alpha = sin_w0 / std::sqrt(2.0);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 - cos_w0) * gain_lin / 2.0;
            b1 = (1.0 - cos_w0) * gain_lin;
            b2 = (1.0 - cos_w0) * gain_lin / 2.0;
            break;
        }

        case FilterType::ButterworthHighpass: {
            const double alpha = sin_w0 / std::sqrt(2.0);
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 + cos_w0) * gain_lin / 2.0;
            b1 = -(1.0 + cos_w0) * gain_lin;
            b2 = (1.0 + cos_w0) * gain_lin / 2.0;
            break;
        }

        case FilterType::BesselLowpass: {
            // ADAU1701 / SigmaStudio : Q = 1/sqrt(3) -> alpha = sin(w0) / (2*Q) = sin(w0) * sqrt(3) / 2
            const double alpha = (sin_w0 * std::sqrt(3.0)) / 2.0;
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 - cos_w0) * gain_lin / 2.0;
            b1 = (1.0 - cos_w0) * gain_lin;
            b2 = (1.0 - cos_w0) * gain_lin / 2.0;
            break;
        }

        case FilterType::BesselHighpass: {
            const double alpha = (sin_w0 * std::sqrt(3.0)) / 2.0;
            a0 = 1.0 + alpha;
            a1 = -2.0 * cos_w0;
            a2 = 1.0 - alpha;
            b0 = (1.0 + cos_w0) * gain_lin / 2.0;
            b1 = -(1.0 + cos_w0) * gain_lin;
            b2 = (1.0 + cos_w0) * gain_lin / 2.0;
            break;
        }
    }

    if (a0 == 0.0 || !std::isfinite(a0)) {
        return BiquadCoeffs{};
    }

    const double phase_sign = (band.phase == EqPhase::Deg180) ? -1.0 : 1.0;
    BiquadCoeffs out;
    out.b0 = phase_sign * b0 / a0;
    out.b1 = phase_sign * b1 / a0;
    out.b2 = phase_sign * b2 / a0;
    // ADAU1701 requiert l'inversion de signe des dénominateurs a1 et a2 (inchangés en inversion 180°)
    out.a1 = -a1 / a0;
    out.a2 = -a2 / a0;

    if (!std::isfinite(out.b0) || !std::isfinite(out.b1) || !std::isfinite(out.b2) ||
        !std::isfinite(out.a1) || !std::isfinite(out.a2)) {
        return BiquadCoeffs{};
    }
    return out;
}

int32_t float_to_5_23(double value) {
    if (!std::isfinite(value)) {
        return 0;
    }
    // Format fixe 5.23 signé 28-bit ADAU1701 : 1.0 = 2^23 = 0x00800000.
    // Arrondi au pair (mode d'arrondi par défaut de nearbyint) = round() de Python ; mot masqué
    // sur 28 bits comme dans les maps (le DSP ignore les 4 bits de poids fort).
    constexpr double kMin5_23 = -134217728.0;  // -(2^27)
    constexpr double kMax5_23 = 134217727.0;   // 2^27 - 1
    const double scaled = std::clamp(std::nearbyint(value * 8388608.0), kMin5_23, kMax5_23);
    return static_cast<int32_t>(static_cast<int64_t>(scaled) & 0x0FFFFFFF);
}

int32_t db_to_5_23(double db) {
    if (!std::isfinite(db) || db <= -120.0) {
        return 0;
    }
    return float_to_5_23(std::pow(10.0, db / 20.0));
}

int32_t delay_ms_to_ticks(double ms, double fs_hz) {
    if (!std::isfinite(ms) || !std::isfinite(fs_hz) || ms <= 0.0 || fs_hz <= 0.0) {
        return 0;
    }
    const double ticks = ms * 0.001 * fs_hz;
    return static_cast<int32_t>(std::min(ticks, static_cast<double>(kMaxDelayTicks)));
}

}  // namespace dsproamp::dsp
