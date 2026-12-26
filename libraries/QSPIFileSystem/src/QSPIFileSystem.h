#ifndef QSPIFILESYSTEM_H_
#define QSPIFILESYSTEM_H_

#include "Adafruit_LittleFS.h"

// LittleFS on the flash chip at the PIN_QSPI_* pins of the variant. The nRF52840 has one QSPI, so one object.
class QSPIFileSystem : public Adafruit_LittleFS
{
  public:
    QSPIFileSystem(void);

    // Formats a chip without a filesystem. False if no chip answers.
    bool begin(void);

  private:
    struct lfs_config _config;
};

#endif /* QSPIFILESYSTEM_H_ */
