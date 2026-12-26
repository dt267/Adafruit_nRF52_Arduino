/* 
 * The MIT License (MIT)
 *
 * Copyright (c) 2019 hathach for Adafruit Industries
 *
 * Permission is hereby granted, free of charge, to any person obtaining a copy
 * of this software and associated documentation files (the "Software"), to deal
 * in the Software without restriction, including without limitation the rights
 * to use, copy, modify, merge, publish, distribute, sublicense, and/or sell
 * copies of the Software, and to permit persons to whom the Software is
 * furnished to do so, subject to the following conditions:
 *
 * The above copyright notice and this permission notice shall be included in
 * all copies or substantial portions of the Software.
 *
 * THE SOFTWARE IS PROVIDED "AS IS", WITHOUT WARRANTY OF ANY KIND, EXPRESS OR
 * IMPLIED, INCLUDING BUT NOT LIMITED TO THE WARRANTIES OF MERCHANTABILITY,
 * FITNESS FOR A PARTICULAR PURPOSE AND NONINFRINGEMENT. IN NO EVENT SHALL THE
 * AUTHORS OR COPYRIGHT HOLDERS BE LIABLE FOR ANY CLAIM, DAMAGES OR OTHER
 * LIABILITY, WHETHER IN AN ACTION OF CONTRACT, TORT OR OTHERWISE, ARISING FROM,
 * OUT OF OR IN CONNECTION WITH THE SOFTWARE OR THE USE OR OTHER DEALINGS IN
 * THE SOFTWARE.
 */

#include "InternalFileSystem.h"
#include "flash/flash_nrf5x.h"

#ifdef NRF52840_XXAA
  #define LFS_FLASH_ADDR        0xED000
#else
  #define LFS_FLASH_ADDR        0x6D000
#endif

#define LFS_FLASH_TOTAL_SIZE  (7*FLASH_NRF52_PAGE_SIZE)
#define LFS_BLOCK_SIZE        128

//--------------------------------------------------------------------+
// LFS Disk IO
//--------------------------------------------------------------------+

// context holds the address of the region
static inline uint32_t lba2addr(const struct lfs_config *c, uint32_t block)
{
  return ((uint32_t) c->context) + block * LFS_BLOCK_SIZE;
}

static int _internal_flash_read (const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size)
{
  uint32_t addr = lba2addr(c, block) + off;
  VERIFY( flash_nrf5x_read(buffer, addr, size) > 0, -1);

  return 0;
}

// Program a region in a block. The block must have previously
// been erased. Negative error codes are propogated to the user.
// May return LFS_ERR_CORRUPT if the block should be considered bad.
static int _internal_flash_prog (const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size)
{
  uint32_t addr = lba2addr(c, block) + off;
  VERIFY( flash_nrf5x_write(addr, buffer, size), -1)

  return 0;
}

// Erase a block. A block must be erased before being programmed.
// The state of an erased block is undefined. Negative error codes
// are propogated to the user.
// May return LFS_ERR_CORRUPT if the block should be considered bad.
static int _internal_flash_erase (const struct lfs_config *c, lfs_block_t block)
{
  uint32_t addr = lba2addr(c, block);

  // implement as write 0xff to whole block address
  uint8_t blank[LFS_BLOCK_SIZE];
  memset(blank, 0xFF, sizeof(blank));
  VERIFY( flash_nrf5x_write(addr, blank, sizeof(blank)), -1)

  // flash_nrf5x_flush();

  return 0;
}

// Sync the state of the underlying block device. Negative error codes
// are propogated to the user.
static int _internal_flash_sync (const struct lfs_config *c)
{
  (void) c;
  flash_nrf5x_flush();
  return 0;
}


InternalFileSystem InternalFS;

//--------------------------------------------------------------------+
//
//--------------------------------------------------------------------+

InternalFileSystem::InternalFileSystem(void)
  : InternalFileSystem(LFS_FLASH_ADDR, LFS_FLASH_TOTAL_SIZE)
{

}

InternalFileSystem::InternalFileSystem(uint32_t flash_addr, uint32_t flash_size)
  : Adafruit_LittleFS(&_config)
{
  varclr(&_config);

  _config.context = (void*) flash_addr;

  _config.read = _internal_flash_read;
  _config.prog = _internal_flash_prog;
  _config.erase = _internal_flash_erase;
  _config.sync = _internal_flash_sync;

  _config.read_size = LFS_BLOCK_SIZE;
  _config.prog_size = LFS_BLOCK_SIZE;
  _config.block_size = LFS_BLOCK_SIZE;
  _config.block_count = flash_size / LFS_BLOCK_SIZE;
  _config.lookahead = 128;
}

bool InternalFileSystem::begin(void)
{
  // failed to mount, erase all sector then format and mount again
  if ( !Adafruit_LittleFS::begin() )
  {
    // Erase all sectors of internal flash region for Filesystem.
    uint32_t const start = lba2addr(&_config, 0);
    uint32_t const end   = lba2addr(&_config, _config.block_count);

    for ( uint32_t addr = start; addr < end; addr += FLASH_NRF52_PAGE_SIZE )
    {
      VERIFY( flash_nrf5x_erase(addr) );
    }

    // lfs format
    this->format();

    // mount again if still failed, give up
    if ( !Adafruit_LittleFS::begin() ) return false;
  }

  return true;
}
