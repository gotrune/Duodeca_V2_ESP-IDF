#pragma once

#include <cstddef>

namespace dsproamp::protocol {

/**
 * @brief Réassemble les lignes d'un flux d'octets (UART0, Classic SPP, BLE NUS).
 *
 * Une ligne se termine par '\n' ou '\r' ; les octets nuls sont ignorés. Une ligne plus longue
 * que kMaxLine n'est JAMAIS exécutée, même en partie : elle est ignorée jusqu'à la fin de ligne
 * suivante, puis signalée une seule fois par `on_overflow()` (dans l'ordre du flux).
 *
 * Non thread-safe : une instance par canal, alimentée par une seule tâche.
 */
class LineAssembler {
public:
    static constexpr size_t kMaxLine = 123;

    /**
     * @param on_line     appelé avec (const char *ligne terminée par '\0', size_t longueur) ;
     *                    le tampon n'est valable que pendant l'appel.
     * @param on_overflow appelé sans argument quand une ligne trop longue se termine.
     */
    template <typename OnLine, typename OnOverflow>
    void feed(const char *data, size_t len, OnLine &&on_line, OnOverflow &&on_overflow) {
        for (size_t i = 0; i < len; ++i) {
            const char ch = data[i];
            if (ch == '\n' || ch == '\r') {
                if (discarding_) {
                    discarding_ = false;
                    len_ = 0;
                    on_overflow();
                } else if (len_ > 0) {
                    buf_[len_] = '\0';
                    const size_t n = len_;
                    len_ = 0;
                    on_line(static_cast<const char *>(buf_), n);
                }
            } else if (ch == '\0' || discarding_) {
                continue;
            } else if (len_ >= kMaxLine) {
                discarding_ = true;
                len_ = 0;
            } else {
                buf_[len_++] = ch;
            }
        }
    }

    void reset() {
        len_ = 0;
        discarding_ = false;
    }

private:
    char buf_[kMaxLine + 1] = {};
    size_t len_ = 0;
    bool discarding_ = false;
};

}  // namespace dsproamp::protocol
