#pragma once

// Types des amplificateurs TAS5760M partagés (configuration, protocole, écran) sans dépendre du pilote.

#include <cstddef>
#include <cstdint>

namespace dsproamp::amp {

enum class AmpIndex : uint8_t {
    kAmp0 = 0,
    kAmp1 = 1,
    kCount = 2,
};

enum class Register : uint8_t {
    DeviceId = 0x00,
    PowerControl = 0x01,
    DigitalControl = 0x02,
    VolumeCtrlCfg = 0x03,
    LeftVolCtrl = 0x04,
    RightVolCtrl = 0x05,
    AnalogControl = 0x06,
    Fault = 0x08,
    DigitalClipper1 = 0x10,
    DigitalClipper2 = 0x11,
};

inline constexpr size_t kRegCount = 18;

struct kDefaultRegisters {
    static constexpr uint8_t PowerControl = 0xFD;
    static constexpr uint8_t DigitalControl = 0x04;
    static constexpr uint8_t VolumeCtrlCfg = 0x80;
    static constexpr uint8_t LeftVolCtrl = 0xCF;
    static constexpr uint8_t RightVolCtrl = 0xCF;
    static constexpr uint8_t AnalogControl = 0x51;
    static constexpr uint8_t Fault = 0x00;
    static constexpr uint8_t DigitalClipper1 = 0xFF;
    static constexpr uint8_t DigitalClipper2 = 0xFC;
};

struct AmpErrors {
    bool clke = false;  // Bit 3 : Clock Error
    bool oce = false;   // Bit 2 : Over Current Error
    bool dce = false;   // Bit 1 : DC Error
    bool ote = false;   // Bit 0 : Over Temperature Error

    static AmpErrors from_fault_reg(uint8_t fault_reg) {
        AmpErrors errs;
        errs.clke = ((fault_reg >> 3) & 0x01U) != 0;
        errs.oce = ((fault_reg >> 2) & 0x01U) != 0;
        errs.dce = ((fault_reg >> 1) & 0x01U) != 0;
        errs.ote = ((fault_reg >> 0) & 0x01U) != 0;
        return errs;
    }

    bool has_errors() const { return clke || oce || dce || ote; }

    uint8_t error_count() const {
        return static_cast<uint8_t>(clke) + static_cast<uint8_t>(oce) +
               static_cast<uint8_t>(dce) + static_cast<uint8_t>(ote);
    }
};

}  // namespace dsproamp::amp
