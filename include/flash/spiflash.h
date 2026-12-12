#ifndef SPIFLASH_H
#define SPIFLASH_H

#include "flash.h"
#include "hal.h"
#include "protocol.h"

#include <stdbool.h>
#include <stddef.h>

/// A 1 Gbit SPI NAND Flash driver. For 1 Gbit nand flash chips,
/// The implementation, addressing, and command codes are generally
/// The same amongst the chips, so we can safely share implementations.
/// At larger flash sizes, the indexing scheme starts becoming less
/// standard so we might have to have a less generic implementation.
namespace Common {
enum class SPIFlashName {
    GD5F1GQ5XE, W25N01GV
};
class SPIFlash final : public Flash {
private:
    Protocol& protocol;
    SPIFlashName name;
    
public:
    SPIFlash(Protocol& protocol_, SPIFlashName name_);
    bool init() override;
};
} // namespace Common

#endif
