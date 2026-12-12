#include "spiflash.h"

#include "hal.h"
#include "log.h"
#include "protocol.h"

// Flash Commands
constexpr uint8_t SET_FEATURE = 0x1F;
constexpr uint8_t WRITE_ENABLE = 0x06;
constexpr uint8_t WRITE_DISABLE = 0x04;
constexpr uint8_t READ_TO_CACHE = 0x13;
constexpr uint8_t READ_FROM_CACHE = 0x03;
constexpr uint8_t PROGRAM_LOAD = 0x02;
constexpr uint8_t PROGRAM_EXECUTE = 0x10;
constexpr uint8_t ERASE = 0xD8;
constexpr uint8_t READ_ID = 0x9F;

// QSPI Flash commands
constexpr uint8_t READ_FROM_CACHE_QUAD_IO = 0xEB;
constexpr uint8_t PROGRAM_LOAD_QUAD = 0x32;

// Flash Sizes, these are only for a 1 Gigabit device!
constexpr uint32_t BLOCK_COUNT = 1024;
constexpr uint32_t PAGES_PER_BLOCK = 64;
constexpr uint32_t PAGE_SIZE = 2048;
constexpr uint32_t BLOCK_SIZE = PAGES_PER_BLOCK * PAGE_SIZE;

// This is a NAND flash which uses 3-byte addressing, this means we have
//
//  | block address | page address |
//  | bytes <15-6>  | bytes <5-0>  |
//
// NAND flashes employ a two step read and progamming process. For reading we
// first fetch the page using the 3-byte addressing to the cache, and then use a
// second command to read from the cache, here we can index the bytes using a
// column address 12 bytes.
//
// For writing, we do the inverse. We populate the cache with bytes using the
// index. After it is filled, we can then write the page to the flash using the
// 3-byte addressing
//
// Note that this flash has a page size of 2048, so we actually only need 11
// bytes for the column address.
namespace {
using namespace Common;

char* get_flash_name(SPIFlashName name) {
    switch (name) {
    case SPIFlashName::GD5F1GQ5XE: return "GD5F1GQ5XE";
    case SPIFlashName::W25N01GV: return "W25N01GV";
    }
    return "Unknown";   
}
    
/// Checks if the ID is correct based on the passed in flash device
bool valid_id(Protocol* protocol, SPIFlashName name) {
    uint8_t cmd[] = {READ_ID, 0x00};
    switch (name) {
    case SPIFlashName::GD5F1GQ5XE: {
        uint8_t data[2] = {0};
        protocol->read(ConstSpan(cmd), Span(data), AddressSize::None);
        return (data[0] == 0xC8 && data[1] == 0x31);
    }
    case SPIFlashName::W25N01GV: {
        uint8_t data[3] = {0};
        protocol->read(ConstSpan(cmd), Span(data), AddressSize::None);
        return (data[0] == 0xEF && data[1] == 0xAA && data[2] == 0x21);
    }
    }
    LOG("Flash ID check failed for %s!\n\r", get_flash_name(name));
    return false;
}

void unlock(Protocol* protocol, SPIFlashName name) {
    uint8_t cmd[] = {SET_FEATURE, 0xA0, 0x00};
    protocol->write(ConstSpan(cmd), {}, AddressSize::Byte2);
    Delay(5000);
    
    // Enable QE feature so we can quad reads and writes
    if (protocol->type() == ProtocolType::QSPI) {
        switch (name) {
        // Need to manually enable quad features
        case SPIFlashName::GD5F1GQ5XE:
            cmd[1] = 0xB0;
            cmd[2] = 0x11;
            protocol->write(ConstSpan(cmd), {}, AddressSize::Byte2);
            break;
        // Winbond has quad enabled by default, so we don't have to
        // do anything
        case SPIFlashName::W25N01GV: break;
        }
        // All done, set it back to quad
        protocol->configure(Config::QSPI_Data4);
    }
}
    
/// Generally needed when you want to write to the flash using execute
int write_enable(Protocol* protocol) {
    uint8_t cmd[] = {WRITE_ENABLE};
    return protocol->write(ConstSpan(cmd), {}, AddressSize::None);
}

/// Read a page from the flash into the `buffer`.
///
///  `block` must be less than the block-count
///  `offset` must be less than than the block-size
///  `size` can be larger than the page-size, but this function will only
///   read up to the page-size boundary
///
/// Returns the number of bytes read.
uint32_t read_page(Protocol* protocol, const uint32_t block,
                   const uint32_t offset, void* buffer, uint32_t size) {
    assert(block < BLOCK_COUNT);
    assert(offset < BLOCK_SIZE);

    // This combines the block and offset to create our 3-byte address
    // Notice that `block * PAGES_PER_BLOCK` is equivalent to
    // `block << 6`, which is why this code here works.
    uint32_t addr = block * PAGES_PER_BLOCK + (offset / PAGE_SIZE);
    uint8_t cmd1[] = {
        READ_TO_CACHE,        // our op code
        (addr & 0xFF0000) >> 16,   // first byte of the address
        (addr & 0x00FF00) >> 8,    // second byte
        (addr & 0x0000FF)          // third byte
    };
    protocol->write(ConstSpan(cmd1), {}, AddressSize::Byte3);
    Delay(2);  // maximum delay for reading to cache

    // We can then use the column address to read offsets into the page
    uint16_t col = offset % PAGE_SIZE;
    uint32_t read_size = std::min(size, PAGE_SIZE - col);
    auto cmdlen = protocol->type() == ProtocolType::QSPI ? 5 : 4;
    uint8_t cmd2[] = {
        protocol->type() == ProtocolType::QSPI ? READ_FROM_CACHE_QUAD_IO
                                               : READ_FROM_CACHE,
        (col & 0x0F00) >> 8, // first 4 bytes are not needed,
        (col & 0x00FF),      // remember that we only need 12 bytes
        0x00,                // we need a dummy byte (from datasheet)
        0x00 // for qspi we need another dummy byte (for 4 clock cycles)
    };
    // We use the QUAD IO feature of our flash for even more read speed This
    // requires us to use four address lines though
    protocol->configure(Config::QSPI_Address4);
    auto* buf = static_cast<uint8_t*>(buffer);
    protocol->read(ConstSpan(cmd2, cmdlen), Span(buf, read_size),
                   AddressSize::Byte2);
    // Unset it now that we are done
    protocol->configure(Config::QSPI_Address1);

    return read_size;
}

/// Write a page from the `buffer` into the flash
///
///  `block` must be less than the block-count
///  `offset` must be less than than the block-size
///  `size` can be larger than the page-size, but this function will only
///   write up to the page-size boundary
///
/// Returns the number of bytes written.
uint32_t write_page(Protocol* protocol, const uint32_t block,
                    const uint32_t offset, const void* buffer,
                    const uint32_t size) {
    assert(block < BLOCK_COUNT);
    assert(offset < BLOCK_SIZE);

    // Note that there isn't a QUAD IO load command so we don't have to
    // configure four address lines like we did before.
    uint16_t col = offset % PAGE_SIZE;
    uint32_t write_size = std::min(size, PAGE_SIZE - col);
    uint8_t cmd1[] = {
        protocol->type() == ProtocolType::QSPI ? PROGRAM_LOAD_QUAD
                                               : PROGRAM_LOAD,
        (col & 0x0F00) >> 8, // similar to before, the first 4 bytes
        (col & 0x00FF)       // are not needed, hence the 0x0F00
    };
    auto* buf = static_cast<const uint8_t*>(buffer);
    if (write_enable(protocol) != 0)
        return 0;

    protocol->write(ConstSpan(cmd1), ConstSpan(buf, write_size),
                    AddressSize::Byte2);

    // if (write_enable(protocol) != 0)
    //     return 0;
    uint32_t addr = block * PAGES_PER_BLOCK + (offset / PAGE_SIZE);
    uint8_t cmd2[] = {
        PROGRAM_EXECUTE,
        (addr & 0xFF0000) >> 16, // execute essentially writes the page
        (addr & 0x00FF00) >> 8,  // to the flash, so you use load
        (addr & 0x0000FF)        // to fill a page, and execute to write it
    };
    protocol->write(ConstSpan(cmd2), {}, AddressSize::Byte3);
    Delay(1); // maximum delay required for executing

    return write_size;
}

/// LFS can handle a size which is larger than a page, so we need to handle
/// that in both our writes and reads. This is why we need these next  
/// two functions even though we already have page read and writes
bool read(Protocol* protocol, uint32_t block, uint32_t offset, void* buffer,
          uint32_t size) {
    uint8_t* buf = (uint8_t*)buffer;
    while (size > 0) {
        uint32_t s = read_page(protocol, block, offset, buf, size);
        if (s == 0)
            return false;
        size -= s;
        offset += s;
        buf += s;
    }
    return true;
}

bool write(Protocol* protocol, uint32_t block, uint32_t offset,
           const void* buffer, uint32_t size) {
    uint8_t* buf = (uint8_t*)buffer;
    while (size > 0) {
        uint32_t s = write_page(protocol, block, offset, buf, size);
        if (s == 0)
            return false;
        size -= s;
        offset += s;
        buf += s;
    }
    return true;
}

bool erase(Protocol* protocol, uint32_t block) {
    // Erase acts on blocks and not pages, so we should only have the block
    // section of the address set and not the page section.
    uint32_t addr = block * PAGES_PER_BLOCK;
    if (write_enable(protocol) != 0)
        return false;
    uint8_t cmd[] = {
        ERASE,
        (addr & 0xFF0000) >> 16,  // Erase only takes the address
        (addr & 0x00FF00) >> 8,   // remember that this is because 
        (addr & 0x0000FF)         // it operates on whiole blocks
    };
    protocol->write(ConstSpan(cmd), {}, AddressSize::Byte3);
    Delay(12); // maximum delay required for erases
    return true;
}

int lfs_read(const struct lfs_config* c, lfs_block_t block, lfs_off_t offset,
             void* data, lfs_size_t size) {
    auto* protocol = static_cast<Protocol*>(c->context);
    if (!read(protocol, block, offset, data, size))
        return LFS_ERR_IO;
    return LFS_ERR_OK;
}

int lfs_prog(const struct lfs_config* c, lfs_block_t block, lfs_off_t offset,
             const void* data, lfs_size_t size) {
    auto* protocol = static_cast<Protocol*>(c->context);
    if (!write(protocol, block, offset, data, size))
        return LFS_ERR_IO;
    return LFS_ERR_OK;
}

int lfs_erase(const struct lfs_config* c, lfs_block_t block) {
    auto* protocol = static_cast<Protocol*>(c->context);
    if (!erase(protocol, block))
        return LFS_ERR_IO;
    return LFS_ERR_OK;
}

/// No-op, not required for flash
int lfs_sync(const struct lfs_config* c) { return LFS_ERR_OK; }
} // namespace

namespace Common {
SPIFlash::SPIFlash(Protocol& protocol_, SPIFlashName name_) : protocol(protocol_), name(name_) {
    assert(protocol.type() == ProtocolType::SPI ||
           protocol.type() == ProtocolType::QSPI);
    config.context = &protocol;
    config.read = lfs_read;
    config.prog = lfs_prog;
    config.erase = lfs_erase;
    config.sync = lfs_sync;

    config.read_size = PAGE_SIZE;
    config.prog_size = PAGE_SIZE;
    config.block_size = BLOCK_SIZE;
    config.block_count = BLOCK_COUNT;
    config.cache_size = PAGE_SIZE;
    config.lookahead_size = 128;
    config.block_cycles = 512;
}

bool SPIFlash::init() {
    // If using QSPI, we have to set this for some commands
    protocol.configure(Config::QSPI_Data1);
    // Check if the id matches
    if (!valid_id(&protocol, name))
        return false;

    // Enable writes to the flash as a whole, by setting Protection
    // to 0x00, so nothing is protected.
    if (write_enable(&protocol) != 0)
        return false;
    
    // Unlock flash (most chips boot up in protected mode)
    unlock(&protocol, name);

    LOG("Flash init finished!\n\r");
    return true;
}
} // namespace Common
