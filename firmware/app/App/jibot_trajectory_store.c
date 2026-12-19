#include "jibot_trajectory_store.h"

#include "jibot_motion.h"
#include "z_w25q64.h"
#include <string.h>

#define TRAJECTORY_MAGIC 0x31524a54u
#define TRAJECTORY_VERSION 1u
#define TRAJECTORY_COMMITTED 0x54494d43u

/* Two reserved sectors between the factory action groups and config at 0x7ff000. */
static const uint32_t slot_address[] = {0x7fd000u, 0x7fe000u};

enum {
    MAGIC_OFFSET = 0,
    VERSION_OFFSET = 4,
    COUNT_OFFSET = 6,
    SEQUENCE_OFFSET = 8,
    POINTS_OFFSET = 12,
    POINT_SIZE = 2 * (1 + JIBOT_JOINTS),
    CRC_OFFSET = POINTS_OFFSET + TRAJECTORY_MAX_POINTS * POINT_SIZE,
    COMMIT_OFFSET = CRC_OFFSET + 4,
    SLOT_SIZE = COMMIT_OFFSET + 4
};

typedef struct {
    int slot;
    uint32_t sequence;
    int all_reads_ok;
} SlotSelection;

static uint16_t read_u16(const uint8_t *data)
{
    return (uint16_t)((uint16_t)data[0] | ((uint16_t)data[1] << 8));
}

static uint32_t read_u32(const uint8_t *data)
{
    return (uint32_t)read_u16(data) | ((uint32_t)read_u16(data + 2) << 16);
}

static void write_u16(uint8_t *data, uint16_t value)
{
    data[0] = (uint8_t)value;
    data[1] = (uint8_t)(value >> 8);
}

static void write_u32(uint8_t *data, uint32_t value)
{
    write_u16(data, (uint16_t)value);
    write_u16(data + 2, (uint16_t)(value >> 16));
}

static uint32_t payload_crc(const uint8_t *data)
{
    uint32_t crc = UINT32_MAX;
    unsigned index;
    unsigned bit;

    for (index = 0; index < CRC_OFFSET; ++index) {
        crc ^= data[index];
        for (bit = 0; bit < 8; ++bit) {
            crc = (crc >> 1) ^ (0xedb88320u & (0u - (crc & 1u)));
        }
    }
    return ~crc;
}

static int valid_payload(const uint8_t *data)
{
    const uint16_t count = read_u16(data + COUNT_OFFSET);
    const uint8_t *point = data + POINTS_OFFSET;
    uint16_t previous_time = 0;
    uint16_t time;
    uint16_t position;
    unsigned index;
    unsigned joint;

    if (count < 2u || count > TRAJECTORY_MAX_POINTS || read_u16(point) != 0u) {
        return 0;
    }
    for (index = 0; index < count; ++index, point += POINT_SIZE) {
        time = read_u16(point);
        if (time > TRAJECTORY_DURATION_MS || (index != 0u && time <= previous_time)) {
            return 0;
        }
        previous_time = time;
        for (joint = 0; joint < JIBOT_JOINTS; ++joint) {
            position = read_u16(point + 2u * (1u + joint));
            if (position < JIBOT_PULSE_MIN || position > JIBOT_PULSE_MAX) {
                return 0;
            }
        }
    }
    return 1;
}

static int valid_slot(const uint8_t *data)
{
    return read_u32(data + COMMIT_OFFSET) == TRAJECTORY_COMMITTED
        && read_u32(data + MAGIC_OFFSET) == TRAJECTORY_MAGIC
        && read_u16(data + VERSION_OFFSET) == TRAJECTORY_VERSION
        && read_u32(data + CRC_OFFSET) == payload_crc(data)
        && valid_payload(data);
}

static int encode_payload(uint8_t *data, const Trajectory *record)
{
    uint8_t *point = data + POINTS_OFFSET;
    unsigned index;
    unsigned joint;

    if (record->count < 2u || record->count > TRAJECTORY_MAX_POINTS) {
        return 0;
    }
    memset(data, 0xff, SLOT_SIZE);
    write_u32(data + MAGIC_OFFSET, TRAJECTORY_MAGIC);
    write_u16(data + VERSION_OFFSET, TRAJECTORY_VERSION);
    write_u16(data + COUNT_OFFSET, record->count);
    for (index = 0; index < record->count; ++index, point += POINT_SIZE) {
        write_u16(point, record->points[index].time_ms);
        for (joint = 0; joint < JIBOT_JOINTS; ++joint) {
            write_u16(point + 2u * (1u + joint), record->points[index].position[joint]);
        }
    }
    return valid_payload(data);
}

static void decode_payload(Trajectory *record, const uint8_t *data)
{
    const uint8_t *point = data + POINTS_OFFSET;
    unsigned index;
    unsigned joint;

    record->count = read_u16(data + COUNT_OFFSET);
    for (index = 0; index < record->count; ++index, point += POINT_SIZE) {
        record->points[index].time_ms = read_u16(point);
        for (joint = 0; joint < JIBOT_JOINTS; ++joint) {
            record->points[index].position[joint] = read_u16(point + 2u * (1u + joint));
        }
    }
}

static SlotSelection read_slots(uint8_t *buffer, Trajectory *record)
{
    SlotSelection best = {-1, 0u, 1};
    uint32_t sequence;
    uint32_t advance;
    unsigned slot;

    for (slot = 0; slot < sizeof(slot_address) / sizeof(slot_address[0]); ++slot) {
        if (!SpiFlashTryRead(buffer, slot_address[slot], SLOT_SIZE)) {
            best.all_reads_ok = 0;
            continue;
        }
        if (!valid_slot(buffer)) {
            continue;
        }
        sequence = read_u32(buffer + SEQUENCE_OFFSET);
        advance = sequence - best.sequence;
        if (best.slot < 0 || (advance != 0u && advance < 0x80000000u)) {
            best.slot = (int)slot;
            best.sequence = sequence;
            if (record != NULL) {
                decode_payload(record, buffer);
            }
        }
    }
    return best;
}

int TrajectoryStore_Load(Trajectory *record)
{
    uint8_t buffer[SLOT_SIZE];
    SlotSelection best;

    if (record == NULL || !SpiFlashIsAvailable()) {
        return 0;
    }
    spiFlahsOn(1u);
    best = read_slots(buffer, record);
    spiFlahsOn(0u);
    return best.slot >= 0;
}

static int write_slot(uint32_t address, uint8_t *data, uint8_t *readback)
{
    unsigned index;

    w25x_erase_sector(address / W25Q64_SECTOR_SIZE);
    if (!SpiFlashTryRead(readback, address, SLOT_SIZE)) {
        return 0;
    }
    for (index = 0; index < SLOT_SIZE; ++index) {
        if (readback[index] != 0xffu) {
            return 0;
        }
    }

    w25x_write(data, address, COMMIT_OFFSET);
    if (!SpiFlashTryRead(readback, address, SLOT_SIZE)
        || memcmp(data, readback, SLOT_SIZE) != 0) {
        return 0;
    }

    /* A record becomes eligible for playback only once the marker is written. */
    write_u32(data + COMMIT_OFFSET, TRAJECTORY_COMMITTED);
    w25x_write(data + COMMIT_OFFSET, address + COMMIT_OFFSET, 4u);
    return SpiFlashTryRead(readback, address, SLOT_SIZE) && memcmp(data, readback, SLOT_SIZE) == 0;
}

int TrajectoryStore_Save(const Trajectory *record)
{
    uint8_t data[SLOT_SIZE];
    uint8_t readback[SLOT_SIZE];
    SlotSelection best;
    int saved = 0;

    if (record == NULL || !SpiFlashIsAvailable() || !encode_payload(data, record)) {
        return 0;
    }
    spiFlahsOn(1u);
    best = read_slots(readback, NULL);
    if (best.all_reads_ok) {
        write_u32(data + SEQUENCE_OFFSET, best.sequence + 1u);
        write_u32(data + CRC_OFFSET, payload_crc(data));
        saved = write_slot(slot_address[best.slot == 0 ? 1 : 0], data, readback);
    }
    spiFlahsOn(0u);
    return saved;
}
