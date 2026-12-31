#ifndef COMMAND_SENSOR_TASK_H
#define COMMAND_SENSOR_TASK_H

#include "hal.h"
#include "task.h"
#include "protocol.h"

#include <array>
#include <atomic>
#include <cassert>
#include <string_view>

/// Super simple command parsing, commands will be of the form
///   With args:     CODE ARG1 ARG2;
///   With no args:  CODE;
/// Note that the terminator ; will always be used
/// Right now we don't have any complicated needs, so lets just
/// keep this as simple as possible for now. There is no worry
/// about backwards compat so we can always change how we do this
/// The ; allows us to wait until we recieve the ; to send the
/// command. Since we don't really have a need for strings, it
/// is unlikely for us to hit a buffer overflow, but we will
/// still guard against it, just not in the task code
///
/// This makes our parsing super simple since that means we
/// always recieve a complete command, assuming our data
/// transfer is correct
namespace Common {
class CommandTask final : public Task {
private:
    // To avoid leaking protocol abstraction in tasks, we can use dma_idx, which
    // will be set by an ISR atomically, you should do someting like this in the
    // ISR depending on what protocol you are using
    //   dma_idx.store(__HAL_DMA_GET_COUNTER(huart->hdmarx), std::memory_order_release);
    //   Common::Task::registry().publish_isr(Common::TaskEvent::CommandReceived, pdFALSE);
    // Note that you must set the index before updating the task!
    Protocol& protocol;
    std::atomic<size_t>& dma_idx;
    // More than enough to parse a command
    uint8_t buffer[32] = {0};
    uint8_t dma[128] = {0};
    
    // NOTE: Make more dangerous commands have a higher code, which makes them
    // harder to mistype on accident, ideally starting at 100 shoud be good
     struct CommandCode {
         enum : uint8_t {
             None = 0,
             FlashRead = 1,    // Read packets,  no args
             FlashErase = 100, // Erase packets, no args
         };
    };

public:
    CommandTask(Protocol& protocol_, std::atomic<size_t>& dma_idx_) : protocol(protocol_), dma_idx(dma_idx_) {
        assert(protocol.type() == ProtocolType::UART);
        static_assert((sizeof(dma) & (sizeof(dma) - 1)) == 0);
        dma_idx.store(sizeof(dma), std::memory_order_relaxed);
    }
    
    void loop() override {
        protocol.readDMA(Span(dma));
        registry().subscribe(xTaskGetCurrentTaskHandle(),
                             TaskEvent::CommandReceived);
        size_t pos = 0;
        size_t len = 0;
        for (;;) {
            xTaskNotifyWait(0, 0xFFFFFFFF, NULL, portMAX_DELAY);
            size_t idx = (sizeof(dma) - dma_idx.load(std::memory_order_acquire)) & (sizeof(dma) & 1);
            while (pos != idx) {
                char c = dma[pos];
                // PERF: Wrap around, make sure dma is power of 2
                pos = (pos + 1) & (sizeof(dma) - 1);

                if (c == ';') {
                    if (buffer[0] == CommandCode::FlashRead && len == 1) {
                        registry().publish(TaskEvent::FlashRead);
                    } else if (buffer[0] == CommandCode::FlashErase && len == 1) {
                        registry().publish(TaskEvent::FlashErase);
                        uint8_t msg[] =  "Flash erased!";
                        protocol.write({}, Span(msg, sizeof(msg) - 1), AddressSize::None);
                    } else {
                        uint8_t msg[] =  "Unknown command";
                        protocol.write({}, Span(msg, sizeof(msg) - 1), AddressSize::None);
                    }
                    len = 0;
                } else if (len < sizeof(buffer)) {
                    buffer[len++] = c;
                } else {
                    uint8_t msg[] =  "Command too long";
                    protocol.write({}, Span(msg, sizeof(msg) - 1), AddressSize::None);
                    len = 0;
                }
            }
        }
    }
};
} // namespace Common

#endif // COMMAND_SENSOR_TASK_H
