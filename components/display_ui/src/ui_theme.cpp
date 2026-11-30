#include "display_ui.hpp"

#include <algorithm>

namespace dsproamp::ui {

namespace {
constexpr UiTheme kClassicTheme = {
    "Classic",
    0x0C11,  // bg_deep : Nuit Graphite
    0x2945,  // bg_surface : Ardoise
    0x3186,  // bg_elevated
    0x04FF,  // accent_primary : Bleu neon
    0xFB60,  // accent_secondary : Orange
    0x07E0,  // accent_success : Vert
    0xF904,  // accent_error : Rouge
    0xFB60,  // accent_warning : Orange
    0xFFFF,  // text_primary : Blanc
    0xD69A,  // text_secondary : Gris clair
    0x9CD3,  // text_muted : Gris moyen
    0x4A69,  // border : Acier
    0x04FF,  // glow
    12,      // corner_radius
    0,       // glow_intensity
    false,   // use_glassmorphism
};

constexpr UiTheme kObsidianGlowTheme = {
    "Obsidian Glow",
    0x0821,  // bg_deep : Bleu nuit profond
    0x1082,  // bg_surface : Surface
    0x18C3,  // bg_elevated : Panneau eleve
    0x5C1F,  // accent_primary : Violet moderne
    0x07FF,  // accent_secondary : Cyan neon
    0x2F0A,  // accent_success : Emeraude fonce
    0xFBC0,  // accent_error : Orange corail
    0xFE00,  // accent_warning : Ambre
    0xFFFF,  // text_primary : Blanc pur
    0xE71C,  // text_secondary : Gris tres clair
    0x8C71,  // text_muted : Gris moyen
    0x2945,  // border : Bordure subtile
    0x07FF,  // glow : Cyan glow
    20,      // corner_radius
    60,      // glow_intensity
    true,    // use_glassmorphism
};
}  // namespace

const UiTheme &get_theme(ThemeId id) {
    return (id == ThemeId::ObsidianGlow) ? kObsidianGlowTheme : kClassicTheme;
}

uint16_t blend_rgb565(uint16_t c1, uint16_t c2, float t) {
    const float clamped = std::clamp(t, 0.0f, 1.0f);
    const uint8_t r1 = static_cast<uint8_t>((c1 >> 11) & 0x1F);
    const uint8_t g1 = static_cast<uint8_t>((c1 >> 5) & 0x3F);
    const uint8_t b1 = static_cast<uint8_t>(c1 & 0x1F);
    const uint8_t r2 = static_cast<uint8_t>((c2 >> 11) & 0x1F);
    const uint8_t g2 = static_cast<uint8_t>((c2 >> 5) & 0x3F);
    const uint8_t b2 = static_cast<uint8_t>(c2 & 0x1F);

    const uint8_t r = static_cast<uint8_t>(static_cast<float>(r1) + static_cast<float>(r2 - r1) * clamped);
    const uint8_t g = static_cast<uint8_t>(static_cast<float>(g1) + static_cast<float>(g2 - g1) * clamped);
    const uint8_t b = static_cast<uint8_t>(static_cast<float>(b1) + static_cast<float>(b2 - b1) * clamped);
    return static_cast<uint16_t>((r << 11) | (g << 5) | b);
}

}  // namespace dsproamp::ui
