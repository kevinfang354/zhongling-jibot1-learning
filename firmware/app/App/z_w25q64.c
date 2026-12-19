/* HAL port of the Jibot1 factory W25Q64 driver from Hangzhou Zhongling. */
#include "z_w25q64.h"
#include "spi.h"

#include <string.h>

#define W25Q_PAGE_SIZE 256u
#define W25Q_CAPACITY (W25Q64_SECTOR_SIZE * W25Q64_SECTOR_NUM)
#define FLASH_TRANSFER_TIMEOUT_MS 25u
#define FLASH_PROGRAM_TIMEOUT_MS 30u
#define FLASH_SECTOR_TIMEOUT_MS 600u
#define FLASH_CHIP_TIMEOUT_MS 100000u
#define FLASH_STATUS_BUSY 0x01u
#define FLASH_STATUS_WEL 0x02u

static u8 bus_enabled;
static u8 flash_available;
static u8 sector_buffer[W25Q64_SECTOR_SIZE];

static u16 smaller_length(u16 first, u16 second)
{
    return first < second ? first : second;
}

static int flash_range_valid(u32 address, u16 length)
{
    return address < W25Q_CAPACITY && length <= W25Q_CAPACITY - address;
}

void spiFlahsOn(u8 enabled)
{
    GPIO_InitTypeDef pins = {0};

    /* PB13 doubles as SPI2 SCK and the active-low status LED on this board. */
    SPI_FLASH_CS(GPIO_PIN_SET);
    if (enabled != 0u && bus_enabled != 0u) {
        return;
    }

    pins.Pin = GPIO_PIN_13;
    pins.Speed = GPIO_SPEED_FREQ_HIGH;
    if (enabled != 0u) {
        pins.Mode = GPIO_MODE_AF_PP;
        HAL_GPIO_Init(GPIOB, &pins);
        __HAL_SPI_ENABLE(&hspi2);
        bus_enabled = 1u;
    } else {
        __HAL_SPI_DISABLE(&hspi2);
        pins.Mode = GPIO_MODE_OUTPUT_PP;
        HAL_GPIO_Init(GPIOB, &pins);
        bus_enabled = 0u;
    }
}

static void spi_set_prescaler(u32 prescaler)
{
    __HAL_SPI_DISABLE(&hspi2);
    MODIFY_REG(hspi2.Instance->CR1, SPI_CR1_BR, prescaler);
    if (bus_enabled != 0u) {
        __HAL_SPI_ENABLE(&hspi2);
    }
}

void SpiSetSpeedLow(void)
{
    spi_set_prescaler(SPI_BAUDRATEPRESCALER_128);
}

void SpiSetSpeedHigh(void)
{
    spi_set_prescaler(hspi2.Init.BaudRatePrescaler);
}

u8 SpiWriteRead(u8 data)
{
    u8 received = 0xffu;

    if (bus_enabled != 0u) {
        (void)HAL_SPI_TransmitReceive(&hspi2, &data, &received, 1u, FLASH_TRANSFER_TIMEOUT_MS);
    }
    return received;
}

static int flash_send(u8 *data, u16 length)
{
    return HAL_SPI_Transmit(&hspi2, data, length, FLASH_TRANSFER_TIMEOUT_MS) == HAL_OK;
}

static int flash_exchange(u8 *data, u8 *received, u16 length)
{
    int ok;

    if (bus_enabled == 0u) {
        return 0;
    }
    SPI_FLASH_CS(GPIO_PIN_RESET);
    ok = HAL_SPI_TransmitReceive(&hspi2, data, received, length, FLASH_TRANSFER_TIMEOUT_MS) == HAL_OK;
    SPI_FLASH_CS(GPIO_PIN_SET);
    return ok;
}

static int flash_command(u8 *data, u16 length)
{
    int ok;

    if (bus_enabled == 0u) {
        return 0;
    }
    SPI_FLASH_CS(GPIO_PIN_RESET);
    ok = flash_send(data, length);
    SPI_FLASH_CS(GPIO_PIN_SET);
    return ok;
}

static int flash_command_byte(u8 command)
{
    return flash_command(&command, 1u);
}

u16 SpiFlashReadID(void)
{
    u8 request[] = {W25X_ManufactDeviceID, 0u, 0u, 0u, 0xffu, 0xffu};
    u8 received[sizeof(request)];

    if (!flash_exchange(request, received, sizeof(request))) {
        return 0xffffu;
    }
    return ((u16)received[4] << 8) | received[5];
}

void SpiFlashInit(void)
{
    u8 request[] = {W25X_JedecDeviceID, 0xffu, 0xffu, 0xffu};
    u8 received[sizeof(request)];

    spiFlahsOn(1u);
    SpiSetSpeedHigh();
    SpiFlashWakeUp();

    /* Some compatible 64-Mbit parts have a different manufacturer ID. */
    flash_available = SpiFlashReadID() == W25Q64;
    if (flash_available == 0u && flash_exchange(request, received, sizeof(request))) {
        flash_available = received[1] != 0xffu && received[1] != 0u && received[3] == 0x17u;
    }
}

u8 SpiFlashIsAvailable(void)
{
    return flash_available;
}

static int flash_status(u8 *status)
{
    u8 request[] = {W25X_ReadStatusReg, 0xffu};
    u8 received[sizeof(request)];

    if (!flash_exchange(request, received, sizeof(request))) {
        return 0;
    }
    *status = received[1];
    return *status != 0xffu;
}

u8 SpiFlashReadSR(void)
{
    u8 status = 0xffu;
    (void)flash_status(&status);
    return status;
}

static int flash_wait_ready(u32 timeout_ms)
{
    u32 start = HAL_GetTick();
    u8 status;

    do {
        if (!flash_status(&status)) {
            return 0;
        }
        if ((status & FLASH_STATUS_BUSY) == 0u) {
            return 1;
        }
    } while (HAL_GetTick() - start < timeout_ms);

    return 0;
}

static int flash_enable_write(void)
{
    u8 status;

    return flash_available != 0u && flash_wait_ready(FLASH_SECTOR_TIMEOUT_MS)
        && flash_command_byte(W25X_WriteEnable) && flash_status(&status)
        && (status & FLASH_STATUS_WEL) != 0u;
}

void SpiFlashWriteEnable(void)
{
    (void)flash_enable_write();
}

void SpiFlashWriteDisable(void)
{
    if (flash_available != 0u) {
        (void)flash_command_byte(W25X_WriteDisable);
    }
}

void SpiFlashWriteSR(u8 status)
{
    u8 request[] = {W25X_WriteStatusReg, status};

    if (flash_enable_write() && flash_command(request, sizeof(request))) {
        (void)flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS);
    }
}

static int flash_read(u8 *buffer, u32 address, u16 length)
{
    u8 request[] = {W25X_ReadData, (u8)(address >> 16), (u8)(address >> 8), (u8)address};
    u8 clocks[64];
    u16 chunk;
    int ok;

    if (flash_available == 0u || !flash_range_valid(address, length)
        || !flash_wait_ready(FLASH_SECTOR_TIMEOUT_MS)) {
        return 0;
    }

    memset(clocks, 0xff, sizeof(clocks));
    SPI_FLASH_CS(GPIO_PIN_RESET);
    ok = flash_send(request, sizeof(request));
    while (ok && length != 0u) {
        chunk = smaller_length(length, sizeof(clocks));
        ok = HAL_SPI_TransmitReceive(&hspi2, clocks, buffer, chunk,
                                     FLASH_TRANSFER_TIMEOUT_MS) == HAL_OK;
        buffer += chunk;
        length -= chunk;
    }
    SPI_FLASH_CS(GPIO_PIN_SET);
    return ok;
}

void SpiFlashRead(u8 *buffer, u32 address, u16 length)
{
    if (buffer != NULL && length != 0u && !SpiFlashTryRead(buffer, address, length)) {
        memset(buffer, 0xff, length);
    }
}

int SpiFlashTryRead(u8 *buffer, u32 address, u16 length)
{
    return buffer != NULL && length != 0u && flash_read(buffer, address, length);
}

char SpiFlashReadChar(u32 address)
{
    u8 data;

    SpiFlashRead(&data, address, 1u);
    return (char)data;
}

static int flash_erase_sector(u32 sector)
{
    u32 address = sector * W25Q64_SECTOR_SIZE;
    u8 request[] = {W25X_SectorErase, (u8)(address >> 16), (u8)(address >> 8), (u8)address};

    return sector < W25Q64_SECTOR_NUM && flash_enable_write()
        && flash_command(request, sizeof(request)) && flash_wait_ready(FLASH_SECTOR_TIMEOUT_MS);
}

void SpiFlashEraseSector(u32 sector)
{
    (void)flash_erase_sector(sector);
}

void SpiFlashEraseChip(void)
{
    if (flash_enable_write() && flash_command_byte(W25X_ChipErase)) {
        (void)flash_wait_ready(FLASH_CHIP_TIMEOUT_MS);
    }
}

static int flash_program_page(u8 *buffer, u32 address, u16 length)
{
    u8 request[] = {W25X_PageProgram, (u8)(address >> 16), (u8)(address >> 8), (u8)address};
    int ok;

    if (!flash_enable_write()) {
        return 0;
    }
    SPI_FLASH_CS(GPIO_PIN_RESET);
    ok = flash_send(request, sizeof(request)) && flash_send(buffer, length);
    SPI_FLASH_CS(GPIO_PIN_SET);
    return ok && flash_wait_ready(FLASH_PROGRAM_TIMEOUT_MS);
}

static int flash_program(u8 *buffer, u32 address, u16 length)
{
    u16 chunk;

    while (length != 0u) {
        chunk = smaller_length(length, W25Q_PAGE_SIZE - address % W25Q_PAGE_SIZE);
        if (!flash_program_page(buffer, address, chunk)) {
            return 0;
        }
        buffer += chunk;
        address += chunk;
        length -= chunk;
    }
    return 1;
}

void SpiFlashWritePage(u8 *buffer, u32 address, u16 length)
{
    length = smaller_length(length, W25Q_PAGE_SIZE - address % W25Q_PAGE_SIZE);
    if (buffer != NULL && length != 0u && flash_range_valid(address, length)) {
        (void)flash_program_page(buffer, address, length);
    }
}

void SpiFlashWriteChar(char data, u32 address)
{
    u8 byte = (u8)data;
    SpiFlashWritePage(&byte, address, 1u);
}

void SpiFlashWriteNoCheck(u8 *buffer, u32 address, u16 length)
{
    if (buffer != NULL && flash_range_valid(address, length)) {
        (void)flash_program(buffer, address, length);
    }
}

void SpiFlashWriteSector(u8 *buffer, u32 address, u16 length)
{
    length = smaller_length(length, W25Q64_SECTOR_SIZE - address % W25Q64_SECTOR_SIZE);
    SpiFlashWriteNoCheck(buffer, address, length);
}

void SpiFlashWriteS(u8 *buffer, u32 address, u16 length)
{
    u32 sector_start;
    u16 offset;
    u16 chunk;
    u16 checked;

    if (buffer == NULL || !flash_range_valid(address, length)) {
        return;
    }

    while (length != 0u) {
        offset = (u16)(address % W25Q64_SECTOR_SIZE);
        sector_start = address - offset;
        chunk = smaller_length(length, W25Q64_SECTOR_SIZE - offset);

        if (!flash_read(sector_buffer, sector_start, sizeof(sector_buffer))) {
            return;
        }
        for (checked = 0u; checked < chunk; checked++) {
            if (sector_buffer[offset + checked] != 0xffu) {
                break;
            }
        }

        if (checked == chunk) {
            if (!flash_program(buffer, address, chunk)) {
                return;
            }
        } else {
            /* Keep the other bytes when the target region requires an erase. */
            memcpy(sector_buffer + offset, buffer, chunk);
            if (!flash_erase_sector(sector_start / W25Q64_SECTOR_SIZE)
                || !flash_program(sector_buffer, sector_start, sizeof(sector_buffer))) {
                return;
            }
        }

        buffer += chunk;
        address += chunk;
        length -= chunk;
    }
}

void SpiFlashWrite(u8 *buffer, u32 address, u16 length)
{
    SpiFlashWriteS(buffer, address, length);
}

void SpiFlashWaitBusy(void)
{
    if (flash_available != 0u) {
        (void)flash_wait_ready(FLASH_SECTOR_TIMEOUT_MS);
    }
}

void SpiFlashPowerDown(void)
{
    if (flash_available != 0u && flash_wait_ready(FLASH_SECTOR_TIMEOUT_MS)
        && flash_command_byte(W25X_PowerDown)) {
        HAL_Delay(1u);
    }
}

void SpiFlashWakeUp(void)
{
    if (flash_command_byte(W25X_ReleasePowerDown)) {
        HAL_Delay(1u);
    }
}
