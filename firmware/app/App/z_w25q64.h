#ifndef JIBOT_Z_W25Q64_H
#define JIBOT_Z_W25Q64_H

#include "main.h"
#include "z_type.h"

#define SPI_FLASH_CS(level) \
    HAL_GPIO_WritePin(FLASH_CS_GPIO_Port, FLASH_CS_Pin, (GPIO_PinState)(level))

#define W25Q80 0xEF13u
#define W25Q16 0xEF14u
#define W25Q32 0xEF15u
#define W25Q64 0xEF16u

#define W25Q64_SECTOR_SIZE 4096u
#define W25Q64_SECTOR_NUM 2048u

#define FLASH_ASC16_ADDRESS                 0u
#define FLASH_HZK16_ADDRESS                 0x1000u
#define FLASH_SYSTEM_CONFIG_ADDRESS         0x43000u
#define FLASH_BITMAP1_SIZE_ADDRESS          0x50000u
#define FLASH_BITMAP2_SIZE_ADDRESS          (FLASH_BITMAP1_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAP3_SIZE_ADDRESS          (FLASH_BITMAP2_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAP4_SIZE_ADDRESS          (FLASH_BITMAP3_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAP5_SIZE_ADDRESS          (FLASH_BITMAP4_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAP6_SIZE_ADDRESS          (FLASH_BITMAP5_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAPMAIN_SIZE_ADDRESS       (FLASH_BITMAP6_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAPDS1302_SIZE_ADDRESS     (FLASH_BITMAPMAIN_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAPDS18B20_SIZE_ADDRESS    (FLASH_BITMAPDS1302_SIZE_ADDRESS + 0x28000u)
#define FLASH_BITMAPBLUETOOTH_SIZE_ADDRESS  (FLASH_BITMAPDS18B20_SIZE_ADDRESS + 0x28000u)

#define W25X_WriteEnable          0x06u
#define W25X_WriteDisable         0x04u
#define W25X_ReadStatusReg        0x05u
#define W25X_WriteStatusReg       0x01u
#define W25X_ReadData             0x03u
#define W25X_FastReadData         0x0Bu
#define W25X_FastReadDual         0x3Bu
#define W25X_PageProgram          0x02u
#define W25X_SectorErase          0x20u
#define W25X_BlockErase           0xD8u
#define W25X_ChipErase            0xC7u
#define W25X_PowerDown            0xB9u
#define W25X_ReleasePowerDown     0xABu
#define W25X_DeviceID             0xABu
#define W25X_ManufactDeviceID     0x90u
#define W25X_JedecDeviceID        0x9Fu

void SpiFlashInit(void);
u8 SpiFlashIsAvailable(void);
void SpiSetSpeedLow(void);
void SpiSetSpeedHigh(void);
u8 SpiWriteRead(u8 data);
u16 SpiFlashReadID(void);
u8 SpiFlashReadSR(void);
void SpiFlashWriteSR(u8 status);
void SpiFlashWriteEnable(void);
void SpiFlashWriteDisable(void);
char SpiFlashReadChar(u32 address);
void SpiFlashRead(u8 *buffer, u32 address, u16 length);
int SpiFlashTryRead(u8 *buffer, u32 address, u16 length);
void SpiFlashWrite(u8 *buffer, u32 address, u16 length);
void SpiFlashWriteS(u8 *buffer, u32 address, u16 length);
void SpiFlashWriteChar(char data, u32 address);
void SpiFlashWritePage(u8 *buffer, u32 address, u16 length);
void SpiFlashWriteSector(u8 *buffer, u32 address, u16 length);
void SpiFlashWriteNoCheck(u8 *buffer, u32 address, u16 length);
void SpiFlashEraseSector(u32 sector);
void SpiFlashEraseChip(void);
void SpiFlashWaitBusy(void);
void SpiFlashPowerDown(void);
void SpiFlashWakeUp(void);
void spiFlahsOn(u8 enabled);

#define w25x_init() SpiFlashInit()
#define w25x_readId() SpiFlashReadID()
#define w25x_read(buf, addr, len) SpiFlashRead((buf), (addr), (len))
#define w25x_write(buf, addr, len) SpiFlashWriteNoCheck((buf), (addr), (len))
#define w25x_writeS(buf, addr, len) SpiFlashWriteS((buf), (addr), (len))
#define w25x_erase_sector(sector) SpiFlashEraseSector(sector)
#define w25x_wait_busy() SpiFlashWaitBusy()

#endif
