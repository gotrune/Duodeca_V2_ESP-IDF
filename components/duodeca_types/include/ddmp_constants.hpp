#pragma once

// FICHIER GÉNÉRÉ par Python/tools/gen_ddmp_constants.py depuis duodeca_dsp/dspmap/ddmp_spec.json : ne pas modifier.

#include <cstddef>
#include <cstdint>

namespace dsproamp::ddmp_spec {

inline constexpr char kMagic[4] = {'D', 'D', 'M', 'P'};
inline constexpr uint16_t kVersion = 2;
inline constexpr uint16_t kVersionMin = 1;
inline constexpr uint16_t kHeaderSize = 64;
inline constexpr size_t kMaxMapSize = 32768;
inline constexpr uint16_t kMaxParamRamAddr = 1023;
inline constexpr uint8_t kMaxSampleRateMode = 1;

inline constexpr uint8_t kRecWrite = 1;
inline constexpr uint8_t kRecDelay = 2;
inline constexpr uint8_t kRecRole = 3;
inline constexpr uint8_t kRecMeta = 4;
inline constexpr uint8_t kRecDesign = 5;
inline constexpr uint8_t kRecHmi = 6;
inline constexpr uint8_t kRecCtrl = 7;

inline constexpr uint8_t kFlagHasRoles = 1;
inline constexpr uint8_t kFlagHasMeta = 2;
inline constexpr uint8_t kFlagHasDesign = 4;
inline constexpr uint8_t kFlagHasHmi = 8;
inline constexpr uint8_t kFlagHasCtrl = 16;

inline constexpr uint16_t kLenRoleV1 = 4;
inline constexpr uint16_t kLenRoleV2 = 6;
inline constexpr uint16_t kLenMeta = 20;
inline constexpr uint16_t kLenMaxHmi = 2048;
inline constexpr uint16_t kLenMaxCtrl = 4096;

inline constexpr uint8_t kContentVersionHmi = 1;
inline constexpr uint8_t kContentVersionCtrl = 1;

inline constexpr uint8_t kRateFamily48kOnly = 0;
inline constexpr uint8_t kRateFamilyUpTo96k = 1;

inline constexpr uint16_t kRoleEqBandFirst = 1;
inline constexpr uint16_t kRoleEqBandLast = 18;
inline constexpr uint16_t kRoleDelay1 = 32;
inline constexpr uint16_t kRoleDelay2 = 33;
inline constexpr uint16_t kRoleDelay3 = 34;
inline constexpr uint16_t kRoleSourceMux = 40;
inline constexpr uint16_t kRoleVolAnalogL = 48;
inline constexpr uint16_t kRoleVolAnalogR = 49;
inline constexpr uint16_t kRoleVolMasterL = 50;
inline constexpr uint16_t kRoleVolMasterR = 51;

}  // namespace dsproamp::ddmp_spec
