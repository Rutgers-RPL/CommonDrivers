#include "uart.h"

namespace Common {
bool UART::read(ConstSpan cmd, Span buffer, AddressSize size) {
    return HAL_UART_Receive(handle, buffer.data(), buffer.size(),
                            HAL_MAX_DELAY);
}

bool UART::write(ConstSpan cmd, ConstSpan buffer, AddressSize size) {
    return HAL_UART_Transmit(handle, buffer.data(), buffer.size(),
                             HAL_MAX_DELAY);
}

bool UART::readDMA(Span buffer) {
    return HAL_UARTEx_ReceiveToIdle_DMA(handle, buffer.data(), buffer.size());
}
} // namespace Common
