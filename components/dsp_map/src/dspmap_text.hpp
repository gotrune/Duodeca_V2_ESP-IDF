#pragma once

// Outils de lecture des lignes de commande partagés par les fichiers du service des maps.

#include <cctype>
#include <cmath>
#include <cstddef>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include "esp_timer.h"

namespace dsproamp::dspmap::text {

inline int64_t now_ms() {
    return esp_timer_get_time() / 1000;
}

inline bool starts_with_ci(const char *s, const char *prefix) {
    if (s == nullptr || prefix == nullptr) {
        return false;
    }
    while (*prefix != '\0') {
        if (*s == '\0' || std::tolower(static_cast<unsigned char>(*s)) !=
                              std::tolower(static_cast<unsigned char>(*prefix))) {
            return false;
        }
        ++s;
        ++prefix;
    }
    return true;
}

inline bool equals_ci(const char *s, const char *word) {
    if (s == nullptr || word == nullptr) {
        return false;
    }
    while (*s != '\0' && *word != '\0') {
        if (std::tolower(static_cast<unsigned char>(*s)) != std::tolower(static_cast<unsigned char>(*word))) {
            return false;
        }
        ++s;
        ++word;
    }
    return *s == '\0' && *word == '\0';
}

inline bool parse_u32_dec(const char *s, size_t len, uint32_t &out_val) {
    if (s == nullptr || len == 0 || len > 10) {
        return false;
    }
    uint64_t v = 0;
    for (size_t i = 0; i < len; ++i) {
        if (s[i] < '0' || s[i] > '9') {
            return false;
        }
        v = v * 10U + static_cast<uint64_t>(s[i] - '0');
        if (v > 0xFFFFFFFFULL) {
            return false;
        }
    }
    out_val = static_cast<uint32_t>(v);
    return true;
}

inline bool parse_float(const char *s, float &out) {
    if (s == nullptr || *s == '\0') {
        return false;
    }
    char *end = nullptr;
    const float v = std::strtof(s, &end);
    if (end == s || *end != '\0' || !std::isfinite(v)) {
        return false;
    }
    out = v;
    return true;
}

inline int hex_val(char c) {
    if (c >= '0' && c <= '9') {
        return c - '0';
    }
    if (c >= 'a' && c <= 'f') {
        return 10 + (c - 'a');
    }
    if (c >= 'A' && c <= 'F') {
        return 10 + (c - 'A');
    }
    return -1;
}

inline bool parse_hex_u32(const char *s, size_t len, size_t min_digits, size_t max_digits, uint32_t &out_val) {
    if (s == nullptr || len < min_digits || len > max_digits) {
        return false;
    }
    uint32_t acc = 0;
    for (size_t i = 0; i < len; ++i) {
        const int v = hex_val(s[i]);
        if (v < 0) {
            return false;
        }
        acc = (acc << 4) | static_cast<uint32_t>(v);
    }
    out_val = acc;
    return true;
}

/** Découpe "a,b" en deux champs ; retourne false si la virgule manque ou s'il y en a plus. */
inline bool split2(const char *arg, const char *&first, size_t &first_len, const char *&second) {
    const char *comma = std::strchr(arg, ',');
    if (comma == nullptr || std::strchr(comma + 1, ',') != nullptr) {
        return false;
    }
    first = arg;
    first_len = static_cast<size_t>(comma - arg);
    second = comma + 1;
    return true;
}

/** Décode une chaîne hexadécimale (longueur paire) dans `out`. */
inline bool decode_hex(const char *hex, size_t hex_len, uint8_t *out) {
    for (size_t i = 0; i < hex_len / 2; ++i) {
        const int hi = hex_val(hex[2 * i]);
        const int lo = hex_val(hex[2 * i + 1]);
        if (hi < 0 || lo < 0) {
            return false;
        }
        out[i] = static_cast<uint8_t>((hi << 4) | lo);
    }
    return true;
}

}  // namespace dsproamp::dspmap::text
