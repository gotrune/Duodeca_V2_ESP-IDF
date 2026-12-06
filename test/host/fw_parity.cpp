// Banc de parité appli / firmware : appelle les conversions réelles du firmware (compilées sur PC
// avec test/host/stubs) et imprime les mots 5.23 ; Python/tests/test_firmware_parity.py compare
// chaque ligne à la référence Python (dsp_math, registry.compute_params, controls, mock_transport).
//
// Entrée (une requête par ligne) :
//   EQ <type> <freq> <q> <s> <bw> <boost> <gain> <phase180> <on> <fs>
//   DB <db>                 gain dB -> 5.23 (volumes analogique / maître, contrôles GAIN_DB)
//   DELAY <ms> <fs>         délai de rôle -> échantillons
//   CTRL <hex> <index> <value> <fs>   enregistrement CTRL complet -> mots du contrôle n° index
//   LOAD <hex>              map DDMP complète -> code de check_ddmp_records (0 = chargeable)
//   BUILTIN                 code de check_ddmp_records pour la map d'usine embarquée
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "adau1701.hpp"
#include "ctrl_table.hpp"

using namespace dsproamp;

// Accès à la map d'usine embarquée sans compiler adau1701.cpp (qui pilote l'I2C)
namespace dsproamp::dsp {
extern const uint8_t kBuiltinMapBytes[];
extern const size_t kBuiltinMapLen;
const uint8_t *builtin_map_data() { return kBuiltinMapBytes; }
size_t builtin_map_size() { return kBuiltinMapLen; }
}  // namespace dsproamp::dsp

int main() {
    char kind[16];
    while (std::scanf("%15s", kind) == 1) {
        if (std::strcmp(kind, "EQ") == 0) {
            unsigned type, phase, on;
            float freq, q, s, bw, boost, gain, fs;
            if (std::scanf("%u %f %f %f %f %f %f %u %u %f", &type, &freq, &q, &s, &bw, &boost, &gain, &phase, &on,
                           &fs) != 10) {
                return 2;
            }
            dsp::EqBandConfig b;
            b.filter_type = static_cast<dsp::FilterType>(type);
            b.freq = freq;
            b.Q = q;
            b.S = s;
            b.bandwidth = bw;
            b.boost = boost;
            b.gain = gain;
            b.phase = phase ? dsp::EqPhase::Deg180 : dsp::EqPhase::Deg0;
            b.state = on ? dsp::EqState::On : dsp::EqState::Off;
            const dsp::BiquadCoeffs c = dsp::compute_biquad(b, fs);
            std::printf("%ld %ld %ld %ld %ld\n", static_cast<long>(dsp::float_to_5_23(c.b0)),
                        static_cast<long>(dsp::float_to_5_23(c.b1)), static_cast<long>(dsp::float_to_5_23(c.b2)),
                        static_cast<long>(dsp::float_to_5_23(c.a1)), static_cast<long>(dsp::float_to_5_23(c.a2)));
        } else if (std::strcmp(kind, "DB") == 0) {
            float db;
            if (std::scanf("%f", &db) != 1) return 2;
            std::printf("%ld\n", static_cast<long>(dsp::db_to_5_23(db)));
        } else if (std::strcmp(kind, "DELAY") == 0) {
            float ms, fs;
            if (std::scanf("%f %f", &ms, &fs) != 2) return 2;
            std::printf("%ld\n", static_cast<long>(dsp::delay_ms_to_ticks(ms, fs)));
        } else if (std::strcmp(kind, "CTRL") == 0) {
            static char hex[16384];
            unsigned index;
            float value, fs;
            if (std::scanf("%16383s %u %f %f", hex, &index, &value, &fs) != 4) return 2;
            std::vector<uint8_t> rec(std::strlen(hex) / 2);
            for (size_t i = 0; i < rec.size(); ++i) {
                unsigned byte = 0;
                std::sscanf(hex + 2 * i, "%2x", &byte);
                rec[i] = static_cast<uint8_t>(byte);
            }
            static dspmap::CtrlTable table;
            if (!dspmap::parse_ctrl_record(rec.data(), rec.size(), table) || index >= table.count) {
                std::printf("INVALID\n");
                continue;
            }
            int32_t words[dspmap::kCtrlMaxWords];
            const size_t n = dspmap::encode_ctrl_value(table.items[index], value, fs, words, dspmap::kCtrlMaxWords);
            for (size_t i = 0; i < n; ++i) std::printf("%ld ", static_cast<long>(words[i]));
            std::printf("\n");
        } else if (std::strcmp(kind, "LOAD") == 0) {
            static char hexmap[70000];
            if (std::scanf("%69999s", hexmap) != 1) return 2;
            std::vector<uint8_t> raw(std::strlen(hexmap) / 2);
            for (size_t i = 0; i < raw.size(); ++i) {
                unsigned byte = 0;
                std::sscanf(hexmap + 2 * i, "%2x", &byte);
                raw[i] = static_cast<uint8_t>(byte);
            }
            std::printf("%u\n", static_cast<unsigned>(dsp::check_ddmp_records(raw.data(), raw.size())));
        } else if (std::strcmp(kind, "BUILTIN") == 0) {
            std::printf("%u\n", static_cast<unsigned>(dsp::check_ddmp_records(dsp::builtin_map_data(),
                                                                                dsp::builtin_map_size())));
        } else {
            return 3;
        }
        std::fflush(stdout);
    }
    return 0;
}
