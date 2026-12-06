#include "command_protocol.hpp"

#include <cctype>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>

namespace dsproamp::protocol {

namespace {
bool is_ws(char c) {
    return c == ' ' || c == '\t' || c == '\r' || c == '\n';
}

void trim_span(const char *&start, size_t &len) {
    while (len > 0 && is_ws(start[0])) {
        ++start;
        --len;
    }
    while (len > 0 && is_ws(start[len - 1])) {
        --len;
    }
}

bool starts_with_ci(const char *s, size_t len, const char *prefix) {
    const size_t plen = std::strlen(prefix);
    if (len < plen) {
        return false;
    }
    for (size_t i = 0; i < plen; ++i) {
        if (std::tolower(static_cast<unsigned char>(s[i])) !=
            std::tolower(static_cast<unsigned char>(prefix[i]))) {
            return false;
        }
    }
    return true;
}

bool parse_int_token(const char *begin, const char *end, int32_t &out_val) {
    while (begin < end && is_ws(*begin)) {
        ++begin;
    }
    while (end > begin && is_ws(*(end - 1))) {
        --end;
    }
    if (begin >= end || static_cast<size_t>(end - begin) >= 32) {
        return false;
    }
    char tmp[32];
    const size_t n = static_cast<size_t>(end - begin);
    std::memcpy(tmp, begin, n);
    tmp[n] = '\0';

    char *parse_end = nullptr;
    const long v = std::strtol(tmp, &parse_end, 10);
    if (parse_end == tmp || *parse_end != '\0') {
        return false;
    }
    out_val = static_cast<int32_t>(v);
    return true;
}

bool parse_float_token(const char *begin, const char *end, float &out_val) {
    while (begin < end && is_ws(*begin)) {
        ++begin;
    }
    while (end > begin && is_ws(*(end - 1))) {
        --end;
    }
    if (begin >= end || static_cast<size_t>(end - begin) >= 32) {
        return false;
    }
    char tmp[32];
    const size_t n = static_cast<size_t>(end - begin);
    std::memcpy(tmp, begin, n);
    tmp[n] = '\0';

    char *parse_end = nullptr;
    const float v = std::strtof(tmp, &parse_end);
    if (parse_end == tmp || *parse_end != '\0' || !std::isfinite(v)) {
        return false;
    }
    out_val = v;
    return true;
}

bool parse_numeric_payload(const char *s, size_t len, ParsedCommand &out_cmd) {
    if (s == nullptr || len == 0 || len >= 120) {
        return false;
    }

    char buf[120];
    std::memcpy(buf, s, len);
    buf[len] = '\0';

    // Normalisation : remplacer les points par des virgules si ce sont des séparateurs
    // Le format legacy PC envoie parfois "3.1.1.250.0" ou "2.1.0.-20.0"
    // ou "11" / "9"
    char sep = '\0';
    if (std::strchr(buf, ',') != nullptr) {
        sep = ',';
    } else {
        // Compter les points pour déterminer si c'est un format délimité par des points (>= 3 points)
        int dot_count = 0;
        for (size_t i = 0; i < len; ++i) {
            if (buf[i] == '.') {
                ++dot_count;
            }
        }
        if (dot_count >= 3) {
            sep = '.';
        }
    }

    if (sep != '\0') {
        const char *c1 = std::strchr(buf, sep);
        const char *c2 = (c1 != nullptr) ? std::strchr(c1 + 1, sep) : nullptr;
        const char *c3 = (c2 != nullptr) ? std::strchr(c2 + 1, sep) : nullptr;

        int32_t type = 0;
        int32_t module = 0;
        int32_t select = 0;
        float val = 0.0f;

        if (c1 != nullptr && c2 != nullptr && c3 != nullptr) {
            // 4 tokens : "type,module,select,valeur" (la valeur peut contenir un point décimal même si sep=='.')
            if (parse_int_token(buf, c1, type) &&
                parse_int_token(c1 + 1, c2, module) &&
                parse_int_token(c2 + 1, c3, select) &&
                parse_float_token(c3 + 1, buf + len, val)) {
                out_cmd.kind = CommandKind::NumericCsv;
                out_cmd.type = type;
                out_cmd.module = module;
                out_cmd.select = select;
                out_cmd.value = val;
                return true;
            }
        } else if (c1 != nullptr && c2 == nullptr) {
            // 2 tokens : "type,module" -> select=0, val=0
            if (parse_int_token(buf, c1, type) &&
                parse_int_token(c1 + 1, buf + len, module)) {
                out_cmd.kind = CommandKind::NumericCsv;
                out_cmd.type = type;
                out_cmd.module = module;
                out_cmd.select = 0;
                out_cmd.value = 0.0f;
                return true;
            }
        } else if (c1 != nullptr && c2 != nullptr && c3 == nullptr) {
            // 3 tokens : "type,module,select" -> val=0
            if (parse_int_token(buf, c1, type) &&
                parse_int_token(c1 + 1, c2, module) &&
                parse_int_token(c2 + 1, buf + len, select)) {
                out_cmd.kind = CommandKind::NumericCsv;
                out_cmd.type = type;
                out_cmd.module = module;
                out_cmd.select = select;
                out_cmd.value = 0.0f;
                return true;
            }
        }
    }

    // Token unique (ex: "11" pour ping, "9" pour readAll, "4" pour reset, "12" pour scan, "5", "6", "13", "14")
    int32_t single_type = 0;
    if (parse_int_token(buf, buf + len, single_type)) {
        out_cmd.kind = CommandKind::NumericCsv;
        out_cmd.type = single_type;
        out_cmd.module = 0;
        out_cmd.select = 0;
        out_cmd.value = 0.0f;
        return true;
    }

    // Fallback espaces (compatibilité Serial.parseInt) : "type module select valeur".
    // Chaque jeton doit être valide en entier et la ligne entièrement consommée : une ligne
    // mal formée ("4abc", "4.5", "4,0,0,0x") est refusée au lieu de devenir "4,0,0,0".
    {
        const char *tok_begin[4] = {};
        const char *tok_end[4] = {};
        int n_tok = 0;
        const char *p = buf;
        const char *const end = buf + len;
        while (p < end) {
            while (p < end && is_ws(*p)) {
                ++p;
            }
            if (p >= end) {
                break;
            }
            if (n_tok >= 4) {
                return false;  // plus de 4 jetons
            }
            tok_begin[n_tok] = p;
            while (p < end && !is_ws(*p)) {
                ++p;
            }
            tok_end[n_tok++] = p;
        }

        int32_t t = 0;
        int32_t m = 0;
        int32_t sel = 0;
        float val = 0.0f;
        if (n_tok >= 1 &&
            parse_int_token(tok_begin[0], tok_end[0], t) &&
            (n_tok < 2 || parse_int_token(tok_begin[1], tok_end[1], m)) &&
            (n_tok < 3 || parse_int_token(tok_begin[2], tok_end[2], sel)) &&
            (n_tok < 4 || parse_float_token(tok_begin[3], tok_end[3], val))) {
            out_cmd.kind = CommandKind::NumericCsv;
            out_cmd.type = t;
            out_cmd.module = m;
            out_cmd.select = sel;
            out_cmd.value = val;
            return true;
        }
    }

    return false;
}
}  // namespace

bool CommandParser::parse(const char *line, ParsedCommand &out_cmd) {
    out_cmd = ParsedCommand{};
    if (line == nullptr) {
        return false;
    }

    const char *s = line;
    size_t len = std::strlen(line);
    trim_span(s, len);
    if (len == 0) {
        return false;
    }

    if (starts_with_ci(s, len, "DUODECA:")) {
        s += 8;
        len -= 8;
        trim_span(s, len);
        if (len == 0) {
            return false;
        }
    }

    if (starts_with_ci(s, len, "BTNAME=") || starts_with_ci(s, len, "BTNAME:")) {
        s += 7;
        len -= 7;
        trim_span(s, len);

        out_cmd.kind = CommandKind::BtName;
        const size_t copy_len = (len < sizeof(out_cmd.text_arg)) ? len : (sizeof(out_cmd.text_arg) - 1);
        if (copy_len > 0) {
            std::memcpy(out_cmd.text_arg, s, copy_len);
        }
        out_cmd.text_arg[copy_len] = '\0';
        return true;
    }

    return parse_numeric_payload(s, len, out_cmd);
}

}  // namespace dsproamp::protocol
