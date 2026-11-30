#include "spi_reg.h"

#include <cstring>

namespace spi_reg {
namespace {

uint8_t s_tx[kMaxBurst + 1];
uint8_t s_rx[kMaxBurst + 1];

bool transfer(spi_device_handle_t device, const uint8_t* tx, uint8_t* rx,
              size_t length) {
    spi_transaction_t transaction = {};
    transaction.length = length * 8;
    transaction.tx_buffer = tx;
    transaction.rx_buffer = rx;
    return spi_device_transmit(device, &transaction) == ESP_OK;
}

}  // namespace

uint8_t read8(spi_device_handle_t device, uint8_t address) {
    const uint8_t tx[2] = {static_cast<uint8_t>(0x80 | address), 0};
    uint8_t rx[2] = {};
    transfer(device, tx, rx, sizeof(rx));
    return rx[1];
}

void write8(spi_device_handle_t device, uint8_t address, uint8_t value) {
    const uint8_t tx[2] = {static_cast<uint8_t>(address & 0x7F), value};
    transfer(device, tx, nullptr, sizeof(tx));
}

bool readBurst(spi_device_handle_t device, uint8_t address, uint8_t* out,
               size_t length) {
    if (!out || length > kMaxBurst) return false;
    s_tx[0] = static_cast<uint8_t>(0x80 | address);
    std::memset(&s_tx[1], 0, length);
    if (!transfer(device, s_tx, s_rx, length + 1)) return false;
    std::memcpy(out, &s_rx[1], length);
    return true;
}

}  // namespace spi_reg
