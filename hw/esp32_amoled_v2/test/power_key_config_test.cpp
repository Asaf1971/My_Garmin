#include "../src/navigation_render/power_key_config.h"

#include <cassert>

struct FakePmic {
    uint8_t registers[256]{};
    int failRead = -1;
    int failWrite = -1;
    int ignoreWrite = -1;
    int writes = 0;

    bool read(uint8_t reg, uint8_t& value) {
        if (reg == failRead) return false;
        value = registers[reg];
        return true;
    }

    bool write(uint8_t reg, uint8_t value) {
        ++writes;
        if (reg == failWrite) return false;
        if (reg != ignoreWrite) registers[reg] = value;
        return true;
    }

    power_key_config::Status configure() {
        return power_key_config::configure(
            [this](uint8_t reg, uint8_t& value) { return read(reg, value); },
            [this](uint8_t reg, uint8_t value) { return write(reg, value); });
    }
};

int main() {
    using power_key_config::Status;
    FakePmic pmic;
    pmic.registers[0x03] = 0x4a;
    pmic.registers[0x27] = 0xb0;
    pmic.registers[0x22] = 0xa5;
    assert(pmic.configure() == Status::OK);
    assert(pmic.registers[0x27] == 0xbb);
    assert(pmic.registers[0x22] == 0xa6);
    pmic.writes = 0;
    assert(pmic.configure() == Status::OK && pmic.writes == 0);

    FakePmic wrong;
    assert(wrong.configure() == Status::WRONG_CHIP && wrong.writes == 0);
    pmic.failRead = 0x27;
    assert(pmic.configure() == Status::READ_ERROR);
    pmic.failRead = -1;
    pmic.registers[0x27] = 0xb0;
    pmic.failWrite = 0x27;
    assert(pmic.configure() == Status::WRITE_ERROR);
    pmic.failWrite = -1;
    pmic.ignoreWrite = 0x27;
    assert(pmic.configure() == Status::VERIFY_ERROR);
    pmic.ignoreWrite = -1;
    assert(pmic.configure() == Status::OK);
    pmic.registers[0x22] = 0xa5;
    pmic.ignoreWrite = 0x22;
    assert(pmic.configure() == Status::VERIFY_ERROR);
}
