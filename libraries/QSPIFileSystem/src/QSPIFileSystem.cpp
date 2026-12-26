#include <Arduino.h>
#include "QSPIFileSystem.h"

// PlatformIO also compiles this for boards without the chip
#ifdef PIN_QSPI_SCK

#include "nrfx_qspi.h"

// Layout on the chip: a change makes the data already there unreadable
#define LFS_PAGE_SIZE     256
#define LFS_BLOCK_SIZE    4096    // erase sector of the chip

#define CMD_READ_STATUS   0x05
#define CMD_READ_ID       0x9F
#define STATUS_BUSY       0x01

#define TIMEOUT_MS        1000    // the slowest operation is a sector erase, up to 400 ms

static StaticSemaphore_t _done_storage;
static SemaphoreHandle_t _done = NULL;

//--------------------------------------------------------------------+
// Chip access
//--------------------------------------------------------------------+

static void qspi_event_cb (nrfx_qspi_evt_t event, void *context)
{
  (void) event;
  (void) context;

  BaseType_t woken = pdFALSE;
  xSemaphoreGiveFromISR(_done, &woken);
  portYIELD_FROM_ISR(woken);
}

template <typename F> static bool transfer (F start)
{
  xSemaphoreTake(_done, 0);   // a transfer that timed out may have ended since
  return start() == NRFX_SUCCESS && xSemaphoreTake(_done, ms2tick(TIMEOUT_MS)) == pdTRUE;
}

static bool command (uint8_t opcode, nrf_qspi_cinstr_len_t length, uint8_t *response)
{
  nrf_qspi_cinstr_conf_t cfg = NRFX_QSPI_DEFAULT_CINSTR(opcode, length);
  cfg.io2_level = true;   // WP
  cfg.io3_level = true;   // HOLD: low makes the chip ignore the command
  return nrfx_qspi_cinstr_xfer(&cfg, NULL, response) == NRFX_SUCCESS;
}

// The end of a transfer is not the end of the work: an erase has only started then (PS 6.19.4), and the last
// page may still be programming.
static bool wait_idle (void)
{
  uint8_t status = 0;
  for ( uint32_t start = millis(); millis() - start < TIMEOUT_MS; delay(1) )
  {
    if ( command(CMD_READ_STATUS, NRF_QSPI_CINSTR_LEN_2B, &status) && !(status & STATUS_BUSY) ) return true;
  }
  return false;
}

//--------------------------------------------------------------------+
// LFS Disk IO
//--------------------------------------------------------------------+

// The DMA reaches word aligned RAM only, and littlefs passes on whole pages of the caller's buffer as they are
static bool dma_can_reach (void const *buffer)
{
  return nrfx_is_in_ram(buffer) && nrfx_is_word_aligned(buffer);
}

static int qspi_read (const struct lfs_config *c, lfs_block_t block, lfs_off_t off, void *buffer, lfs_size_t size)
{
  uint32_t const addr = block * c->block_size + off;
  if ( dma_can_reach(buffer) ) return transfer([=] { return nrfx_qspi_read(buffer, size, addr); }) ? 0 : LFS_ERR_IO;

  uint32_t page[LFS_PAGE_SIZE / 4];
  uint32_t *data = page;
  for ( uint32_t i = 0; i < size; i += LFS_PAGE_SIZE )
  {
    if ( !transfer([=] { return nrfx_qspi_read(data, LFS_PAGE_SIZE, addr + i); }) ) return LFS_ERR_IO;
    memcpy((uint8_t *) buffer + i, page, LFS_PAGE_SIZE);
  }
  return 0;
}

static int qspi_prog (const struct lfs_config *c, lfs_block_t block, lfs_off_t off, const void *buffer, lfs_size_t size)
{
  uint32_t const addr = block * c->block_size + off;
  if ( dma_can_reach(buffer) ) return transfer([=] { return nrfx_qspi_write(buffer, size, addr); }) && wait_idle() ? 0 : LFS_ERR_IO;

  uint32_t page[LFS_PAGE_SIZE / 4];
  uint32_t *data = page;
  for ( uint32_t i = 0; i < size; i += LFS_PAGE_SIZE )
  {
    memcpy(page, (uint8_t const *) buffer + i, LFS_PAGE_SIZE);
    if ( !transfer([=] { return nrfx_qspi_write(data, LFS_PAGE_SIZE, addr + i); }) || !wait_idle() ) return LFS_ERR_IO;
  }
  return 0;
}

static int qspi_erase (const struct lfs_config *c, lfs_block_t block)
{
  uint32_t const addr = block * c->block_size;
  return transfer([=] { return nrfx_qspi_erase(NRF_QSPI_ERASE_LEN_4KB, addr); }) && wait_idle() ? 0 : LFS_ERR_IO;
}

static int qspi_sync (const struct lfs_config *c)
{
  (void) c;
  return 0;   // every write has ended when it returns
}

//--------------------------------------------------------------------+
// QSPIFileSystem
//--------------------------------------------------------------------+

QSPIFileSystem::QSPIFileSystem(void)
  : Adafruit_LittleFS(&_config)
{
  varclr(&_config);

  _config.read = qspi_read;
  _config.prog = qspi_prog;
  _config.erase = qspi_erase;
  _config.sync = qspi_sync;

  _config.read_size = LFS_PAGE_SIZE;
  _config.prog_size = LFS_PAGE_SIZE;
  _config.block_size = LFS_BLOCK_SIZE;
  _config.lookahead = 32;
}

bool QSPIFileSystem::begin(void)
{
  if ( _mounted ) return true;

  _done = xSemaphoreCreateBinaryStatic(&_done_storage);

  nrfx_qspi_config_t cfg;
  varclr(&cfg);

  cfg.pins.sck_pin = g_ADigitalPinMap[PIN_QSPI_SCK];
  cfg.pins.csn_pin = g_ADigitalPinMap[PIN_QSPI_CS];
  cfg.pins.io0_pin = g_ADigitalPinMap[PIN_QSPI_IO0];
  cfg.pins.io1_pin = g_ADigitalPinMap[PIN_QSPI_IO1];
  cfg.pins.io2_pin = g_ADigitalPinMap[PIN_QSPI_IO2];
  cfg.pins.io3_pin = g_ADigitalPinMap[PIN_QSPI_IO3];

  // One data line: the quad modes need a chip specific setting first
  cfg.prot_if.readoc = NRF_QSPI_READOC_FASTREAD;
  cfg.prot_if.writeoc = NRF_QSPI_WRITEOC_PP;
  cfg.prot_if.addrmode = NRF_QSPI_ADDRMODE_24BIT;
  cfg.phy_if.sck_freq = NRF_QSPI_FREQ_32MDIV2;
  cfg.phy_if.spi_mode = NRF_QSPI_MODE_0;
  cfg.irq_priority = 2;

  // nrfx waits 1 ms, but a chip that a reset caught in the middle of an erase takes longer
  nrfx_err_t err = nrfx_qspi_init(&cfg, qspi_event_cb, NULL);
  for ( uint32_t start = millis(); err == NRFX_ERROR_TIMEOUT && millis() - start < TIMEOUT_MS; delay(1) )
  {
    if ( nrf_qspi_event_check(NRF_QSPI, NRF_QSPI_EVENT_READY) ) err = NRFX_SUCCESS;
  }
  VERIFY( err == NRFX_SUCCESS );

  uint8_t id[3] = { 0 };    // manufacturer, type, size as a power of two
  VERIFY( wait_idle() && command(CMD_READ_ID, NRF_QSPI_CINSTR_LEN_4B, id) );
  VERIFY( id[0] != 0x00 && id[0] != 0xFF );
  if ( id[2] < 20 || id[2] > 24 ) id[2] = 20;    // not a size: use the first MB
  _config.block_count = (1UL << id[2]) / LFS_BLOCK_SIZE;

  if ( !Adafruit_LittleFS::begin() )
  {
    this->format();
    if ( !Adafruit_LittleFS::begin() ) return false;
  }

  return true;
}

#endif // PIN_QSPI_SCK
