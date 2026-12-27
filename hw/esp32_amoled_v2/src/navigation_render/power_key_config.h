#pragma once

#include <cstdint>

namespace power_key_config {

enum class Status { OK, READ_ERROR, WRONG_CHIP, WRITE_ERROR, VERIFY_ERROR };

template <typename Read, typename Write>
Status configure(Read read, Write write) {
    uint8_t value;
    if (!read(0x03, value)) return Status::READ_ERROR;
    if (value != 0x4a) return Status::WRONG_CHIP;

    if (!read(0x27, value)) return Status::READ_ERROR;
    const uint8_t timing = static_cast<uint8_t>((value & 0xf0) | 0x0b);
    if (value != timing && !write(0x27, timing)) return Status::WRITE_ERROR;
    if (!read(0x27, value)) return Status::READ_ERROR;
    if ((value & 0x0f) != 0x0b) return Status::VERIFY_ERROR;

    if (!read(0x22, value)) return Status::READ_ERROR;
    const uint8_t shutdown = static_cast<uint8_t>((value & 0xfc) | 0x02);
    if (value != shutdown && !write(0x22, shutdown)) return Status::WRITE_ERROR;
    if (!read(0x22, value)) return Status::READ_ERROR;
    if ((value & 0x03) != 0x02) return Status::VERIFY_ERROR;
    return Status::OK;
}

inline const char* statusText(Status status) {
    switch (status) {
        case Status::OK: return "available";
        case Status::READ_ERROR: return "I2C read failed";
        case Status::WRONG_CHIP: return "unexpected PMIC ID";
        case Status::WRITE_ERROR: return "I2C write failed";
        case Status::VERIFY_ERROR: return "register readback mismatch";
    }
    return "unknown";
}

}  // namespace power_key_config
