#include "filter_codec.hpp"

#include <algorithm>
#include <cmath>
#include <complex>
#include <cstring>

namespace dsproamp::dspmap::filt {

namespace {

constexpr double kPi = 3.14159265358979323846;

struct Coeffs {
    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a1 = 0.0, a2 = 0.0;  // a1/a2 déjà inversés (ADAU1701)
};

float read_f32(const uint8_t *p) {
    const uint32_t u = static_cast<uint32_t>(p[0]) | (static_cast<uint32_t>(p[1]) << 8) |
                       (static_cast<uint32_t>(p[2]) << 16) | (static_cast<uint32_t>(p[3]) << 24);
    float f = 0.0f;
    std::memcpy(&f, &u, sizeof(f));
    return f;
}

// Portage de dsp_math.compute_biquad (codes de type = duodeca_amp.filter_types)
Coeffs rbj_biquad(uint8_t type, double freq, double q_in, double s_in, double bw_in, double boost_db,
                  double gain_db, bool phase_inv, bool enabled, double fs) {
    if (!enabled || fs <= 0.0) {
        return Coeffs{};
    }
    const double f0 = std::max(10.0, std::min(freq, fs * 0.49));
    const double q = std::max(0.05, q_in);
    const double s = std::max(0.05, s_in);
    const double bw = std::max(0.05, bw_in);
    const double A = std::pow(10.0, boost_db / 40.0);
    const double w0 = 2.0 * kPi * f0 / fs;
    const double c = std::cos(w0);
    const double sn = std::sin(w0);
    const double g = std::pow(10.0, gain_db / 20.0);

    double b0 = 1.0, b1 = 0.0, b2 = 0.0, a0 = 1.0, a1 = 0.0, a2 = 0.0;
    switch (type) {
        case 0:  // Peak
        case 1: {  // Parametric
            const double alpha = sn / (2.0 * q);
            a0 = 1.0 + alpha / A;
            a1 = -2.0 * c;
            a2 = 1.0 - alpha / A;
            b0 = (1.0 + alpha * A) * g;
            b1 = (-2.0 * c) * g;
            b2 = (1.0 - alpha * A) * g;
            break;
        }
        case 2: {  // Low Shelf
            const double rad = std::max(0.0, (A + 1.0 / A) * (1.0 / s - 1.0) + 2.0);
            const double alpha = (sn / 2.0) * std::sqrt(rad);
            const double t = 2.0 * std::sqrt(A) * alpha;
            a0 = (A + 1.0) + (A - 1.0) * c + t;
            a1 = -2.0 * ((A - 1.0) + (A + 1.0) * c);
            a2 = (A + 1.0) + (A - 1.0) * c - t;
            b0 = A * ((A + 1.0) - (A - 1.0) * c + t) * g;
            b1 = 2.0 * A * ((A - 1.0) - (A + 1.0) * c) * g;
            b2 = A * ((A + 1.0) - (A - 1.0) * c - t) * g;
            break;
        }
        case 3: {  // High Shelf
            const double rad = std::max(0.0, (A + 1.0 / A) * (1.0 / s - 1.0) + 2.0);
            const double alpha = (sn / 2.0) * std::sqrt(rad);
            const double t = 2.0 * std::sqrt(A) * alpha;
            a0 = (A + 1.0) - (A - 1.0) * c + t;
            a1 = 2.0 * ((A - 1.0) - (A + 1.0) * c);
            a2 = (A + 1.0) - (A - 1.0) * c - t;
            b0 = A * ((A + 1.0) + (A - 1.0) * c + t) * g;
            b1 = -2.0 * A * ((A - 1.0) + (A + 1.0) * c) * g;
            b2 = A * ((A + 1.0) + (A - 1.0) * c - t) * g;
            break;
        }
        case 4:     // Low Pass
        case 8:     // Butterworth Low Pass
        case 10: {  // Bessel Low Pass
            const double alpha = (type == 4) ? sn / (2.0 * q) : (type == 8) ? sn / std::sqrt(2.0)
                                                                            : (sn * std::sqrt(3.0)) / 2.0;
            a0 = 1.0 + alpha;
            a1 = -2.0 * c;
            a2 = 1.0 - alpha;
            if (type == 4) {
                b0 = (1.0 - c) * (g / 2.0);
                b1 = (1.0 - c) * g;
                b2 = (1.0 - c) * (g / 2.0);
            } else {
                b0 = (1.0 - c) * g / 2.0;
                b1 = (1.0 - c) * g;
                b2 = (1.0 - c) * g / 2.0;
            }
            break;
        }
        case 5:     // High Pass
        case 9:     // Butterworth High Pass
        case 11: {  // Bessel High Pass
            const double alpha = (type == 5) ? sn / (2.0 * q) : (type == 9) ? sn / std::sqrt(2.0)
                                                                            : (sn * std::sqrt(3.0)) / 2.0;
            a0 = 1.0 + alpha;
            a1 = -2.0 * c;
            a2 = 1.0 - alpha;
            if (type == 5) {
                b0 = (1.0 + c) * (g / 2.0);
                b1 = -(1.0 + c) * g;
                b2 = (1.0 + c) * (g / 2.0);
            } else {
                b0 = (1.0 + c) * g / 2.0;
                b1 = -(1.0 + c) * g;
                b2 = (1.0 + c) * g / 2.0;
            }
            break;
        }
        case 6: {  // Band Pass
            const double safe_sin = std::max(sn, 1e-9);
            const double alpha = sn * std::sinh((std::log(2.0) / 2.0) * bw * w0 / safe_sin);
            a0 = 1.0 + alpha;
            a1 = -2.0 * c;
            a2 = 1.0 - alpha;
            b0 = alpha * g;
            b1 = 0.0;
            b2 = -alpha * g;
            break;
        }
        case 7: {  // Band Stop
            const double safe_sin = std::max(sn, 1e-9);
            const double alpha = sn * std::sinh((std::log(2.0) / 2.0) * bw * w0 / safe_sin);
            a0 = 1.0 + alpha;
            a1 = -2.0 * c;
            a2 = 1.0 - alpha;
            b0 = g;
            b1 = -2.0 * c * g;
            b2 = g;
            break;
        }
        default:
            break;
    }
    if (a0 == 0.0 || !std::isfinite(a0)) {
        return Coeffs{};
    }
    const double ps = phase_inv ? -1.0 : 1.0;
    return Coeffs{ps * b0 / a0, ps * b1 / a0, ps * b2 / a0, -a1 / a0, -a2 / a0};
}

// Portage de dsp_math.compute_nth_order_biquads
size_t nth_order(uint8_t family, int order, double freq, bool highpass, double ripple_db, double fs,
                 bool enabled, bool phase_inv, Coeffs *out, size_t cap) {
    const int n_stages = std::max(1, order / 2);
    if (static_cast<size_t>(n_stages) > cap) {
        return 0;
    }
    if (!enabled || fs <= 0.0) {
        for (int k = 0; k < n_stages; ++k) {
            out[k] = Coeffs{};
        }
        return static_cast<size_t>(n_stages);
    }
    using cd = std::complex<double>;
    const int N = 2 * n_stages;
    const double wn = std::max(10.0, std::min(freq, fs * 0.49)) / (fs * 0.5);
    const double W = 2.0 * std::tan(kPi * wn / 2.0);
    const double rp = std::max(0.1, ripple_db);

    struct PZ {
        cd pole;
        cd zero;
    };
    PZ sections[16];
    for (int k = 0; k < n_stages; ++k) {
        const double theta = kPi * (2 * k + 1) / (2.0 * N);
        cd pk;
        bool has_zero = false;
        cd zk;
        if (family == 1) {  // Chebyshev 1
            const double eps = std::sqrt(std::pow(10.0, rp / 10.0) - 1.0);
            const double mu = std::asinh(1.0 / eps) / N;
            pk = cd(-std::sinh(mu) * std::sin(theta), std::cosh(mu) * std::cos(theta));
        } else if (family == 2) {  // Chebyshev 2
            const double eps = 1.0 / std::sqrt(std::pow(10.0, rp / 10.0) - 1.0);
            const double mu = std::asinh(1.0 / eps) / N;
            const cd qk(-std::sinh(mu) * std::sin(theta), std::cosh(mu) * std::cos(theta));
            pk = 1.0 / qk;
            zk = cd(0.0, 1.0 / std::cos(theta));
            has_zero = true;
        } else {  // Butterworth
            pk = cd(-std::sin(theta), std::cos(theta));
        }
        cd pk_t;
        cd zk_t;
        bool zero_is_none = false;
        if (highpass) {
            pk_t = W / pk;
            zk_t = has_zero ? (W / zk) : cd(0.0, 0.0);
        } else {
            pk_t = W * pk;
            if (has_zero) {
                zk_t = W * zk;
            } else {
                zero_is_none = true;
            }
        }
        const cd z_pole = (2.0 + pk_t) / (2.0 - pk_t);
        const cd z_zero = zero_is_none ? cd(-1.0, 0.0) : (2.0 + zk_t) / (2.0 - zk_t);
        sections[k] = {z_pole, z_zero};
    }
    std::stable_sort(sections, sections + n_stages,
                     [](const PZ &x, const PZ &y) { return std::abs(x.pole) < std::abs(y.pole); });

    for (int idx = 0; idx < n_stages; ++idx) {
        const cd zp = sections[idx].pole;
        const cd zz = sections[idx].zero;
        const double a1 = -2.0 * zp.real();
        const double a2 = std::pow(std::abs(zp), 2);
        double b0 = 1.0;
        double b1 = -2.0 * zz.real();
        double b2 = (zz.imag() == 0.0 && std::fabs(std::fabs(zz.real()) - 1.0) < 1e-12) ? 1.0 : std::pow(std::abs(zz), 2);
        const double dc = highpass ? (b0 - b1 + b2) / std::max(1e-12, 1.0 - a1 + a2)
                                   : (b0 + b1 + b2) / std::max(1e-12, 1.0 + a1 + a2);
        if (std::fabs(dc) > 1e-12) {
            b0 /= dc;
            b1 /= dc;
            b2 /= dc;
        }
        const double sign = (phase_inv && idx == 0) ? -1.0 : 1.0;
        out[idx] = Coeffs{sign * b0, sign * b1, sign * b2, -a1, -a2};
    }
    return static_cast<size_t>(n_stages);
}

}  // namespace

int32_t to_523(double value) {
    if (!std::isfinite(value)) {
        return 0;
    }
    double scaled = std::nearbyint(value * 8388608.0);  // arrondi au pair, comme round() de Python
    scaled = std::clamp(scaled, -134217728.0, 134217727.0);
    return static_cast<int32_t>(static_cast<int64_t>(scaled) & 0x0FFFFFFF);
}

size_t filter_word_count(const FilterSpec &spec) {
    switch (spec.kind) {
        case FilterKind::Biquad: return (spec.a <= 11) ? 5 : 0;
        case FilterKind::FirstOrder: return 3;
        case FilterKind::NthOrder: {
            if (spec.b < 2 || spec.b > 12 || spec.a > 2) {
                return 0;
            }
            return 5U * static_cast<size_t>(std::max(1, spec.b / 2));
        }
        case FilterKind::Crossover: return 21;
        default: return 0;
    }
}

bool parse_filter_extra(const uint8_t *x, size_t len, FilterSpec &out) {
    if (x == nullptr || len != kFilterExtraLen || x[0] > static_cast<uint8_t>(FilterKind::Crossover)) {
        return false;
    }
    out.kind = static_cast<FilterKind>(x[0]);
    out.a = x[1];
    out.b = x[2];
    out.flags = x[3];
    out.q = read_f32(x + 4);
    out.boost = read_f32(x + 8);
    out.gain = read_f32(x + 12);
    out.s = read_f32(x + 16);
    out.bw = read_f32(x + 20);
    out.ripple = read_f32(x + 24);
    for (float v : {out.q, out.boost, out.gain, out.s, out.bw, out.ripple}) {
        if (!std::isfinite(v)) {
            return false;
        }
    }
    return filter_word_count(out) > 0;
}

size_t encode_filter(const FilterSpec &spec, double freq_hz, double fs_hz, int32_t *out, size_t cap) {
    const size_t n = filter_word_count(spec);
    if (out == nullptr || n == 0 || n > cap) {
        return 0;
    }
    const bool phase_inv = (spec.flags & kFlagPhaseInv) != 0;
    const bool enabled = (spec.flags & kFlagEnabled) != 0;
    const bool highpass = (spec.flags & kFlagHighpass) != 0;
    switch (spec.kind) {
        case FilterKind::Biquad: {
            const Coeffs c = rbj_biquad(spec.a, freq_hz, spec.q, spec.s, spec.bw, spec.boost, spec.gain,
                                        phase_inv, enabled, fs_hz);
            const double w[5] = {c.b0, c.b1, c.b2, c.a1, c.a2};
            for (size_t i = 0; i < 5; ++i) {
                out[i] = to_523(w[i]);
            }
            return 5;
        }
        case FilterKind::FirstOrder: {
            double b0 = 1.0, b1 = 0.0, a1 = 0.0;  // compute_first_order_coeffs
            if (enabled && fs_hz > 0.0) {
                const double f0 = std::max(5.0, std::min(freq_hz, fs_hz * 0.49));
                a1 = std::pow(2.7, -2.0 * kPi * f0 / fs_hz);
                const double g = std::pow(10.0, static_cast<double>(spec.gain) / 20.0) * (phase_inv ? -1.0 : 1.0);
                if (highpass) {
                    b0 = 0.5 * (1.0 + a1) * g;
                    b1 = -b0;
                } else {
                    b0 = (1.0 - a1) * g;
                    b1 = 0.0;
                }
            }
            out[0] = to_523(b0);
            out[1] = to_523(b1);
            out[2] = to_523(a1);
            return 3;
        }
        case FilterKind::NthOrder: {
            Coeffs st[8];
            const size_t k = nth_order(spec.a, spec.b, freq_hz, highpass, spec.ripple, fs_hz, enabled, phase_inv, st, 8);
            if (k * 5 != n) {
                return 0;
            }
            for (size_t s = 0; s < k; ++s) {
                const double w[5] = {st[s].b0, st[s].b1, st[s].b2, st[s].a1, st[s].a2};
                for (size_t i = 0; i < 5; ++i) {
                    out[s * 5 + i] = to_523(w[i]);
                }
            }
            return n;
        }
        case FilterKind::Crossover: {
            // CrossoverFilter2WayAlgDP : [LowInvert, LP, LP, HP, HP], biquads dans l'ordre b0 b1 a1 b2 a2
            out[0] = to_523(spec.a != 0 ? -1.0 : 1.0);
            const Coeffs lp = rbj_biquad(8, freq_hz, 1.41, 1.0, 2.0, 0.0, 0.0, false, true, fs_hz);
            const Coeffs hp = rbj_biquad(9, freq_hz, 1.41, 1.0, 2.0, 0.0, 0.0, false, true, fs_hz);
            const Coeffs *seq[4] = {&lp, &lp, &hp, &hp};
            for (size_t i = 0; i < 4; ++i) {
                const Coeffs &c = *seq[i];
                const double w[5] = {c.b0, c.b1, c.a1, c.b2, c.a2};
                for (size_t j = 0; j < 5; ++j) {
                    out[1 + i * 5 + j] = to_523(w[j]);
                }
            }
            return 21;
        }
        default:
            return 0;
    }
}

}  // namespace dsproamp::dspmap::filt
