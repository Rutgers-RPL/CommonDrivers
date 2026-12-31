#ifndef TASKS_FLASH_TASK_H
#define TASKS_FLASH_TASK_H

#include "base_task.h"
#include "flash.h"
#include "sensor.h"

namespace Common {
class FlashTask final : public Task {
private:
    Flash& flash;
    lfs_file_t& packet_file;
    DoubleBuffer<Packet>& packet;
    Protocol& protocol;
public:
    FlashTask(Flash& flash_, lfs_file_t& packet_file_,
              DoubleBuffer<Packet>& packet_, Protocol& protocol_)
    : flash(flash_), packet_file(packet_file_), packet(packet_), protocol(protocol_) {
        // We might use other protocols later... just in case...
        assert(protocol.type() == ProtocolType::UART);
    };

    void loop() override {
        registry().subscribe(xTaskGetCurrentTaskHandle(),
                             TaskEvent::FlashDisabled | TaskEvent::Telemetry
                                 | TaskEvent::FlashRead | TaskEvent::FlashErase);
        for (;;) {
            // Wait until notified
            uint32_t event;
            xTaskNotifyWait(0, 0xFFFFFFFF, &event, portMAX_DELAY);

            if (event & TaskEvent::Telemetry) {
                // Save to flash
                Packet copy;
                packet.read(copy);
                flash.append(&packet_file, (uint8_t*)&copy, sizeof(copy));
            }

            if (event & TaskEvent::FlashRead) {
                if (flash.seek(&packet_file, 0) < 0) {
                    uint8_t msg[] =  "Unable to seek to position in file";
                    protocol.write({}, Span(msg, sizeof(msg) - 1), AddressSize::None);
                    continue;
                } 
                
                uint8_t buffer[512];
                ssize_t read;
                while ((read = flash.read(&packet_file, buffer)) > 0)
                    protocol.write({}, Span(buffer, static_cast<size_t>(read)), AddressSize::None);
                if (read < 0) {
                    uint8_t msg[] = "Littlefs Error";
                    protocol.write({}, Span(msg, sizeof(msg) - 1), AddressSize::None);
                    protocol.write({}, Span(reinterpret_cast<uint8_t*>(&read), sizeof(read)), AddressSize::None);
                }
            }

            if (event & TaskEvent::FlashErase)
                flash.truncate(&packet_file);


            // Someone notified us to stop task collection, rip flash :(
            if (event & TaskEvent::FlashDisabled) {
                flash.close(&packet_file);
                flash.unmount();
                vTaskDelete(NULL);
                return;
            }
        }
    }
};
} // namespace Common

#endif // TASKS_FLASH_TASK_H
