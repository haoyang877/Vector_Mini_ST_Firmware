/* 两个半字节查表保持线路多项式和初值不变，缩短 CAN FD 满帧校验。 */
#include "yg_protocol_crc.h"

static const uint8_t CRC8_NIBBLE[16] = {
    0x00U,
    0x9BU,
    0xADU,
    0x36U,
    0xC1U,
    0x5AU,
    0x6CU,
    0xF7U,
    0x19U,
    0x82U,
    0xB4U,
    0x2FU,
    0xD8U,
    0x43U,
    0x75U,
    0xEEU,
};

static const uint16_t CRC16_NIBBLE[16] = {
    0x0000U,
    0xBAADU,
    0xCFF7U,
    0x755AU,
    0x2543U,
    0x9FEEU,
    0xEAB4U,
    0x5019U,
    0x4A86U,
    0xF02BU,
    0x8571U,
    0x3FDCU,
    0x6FC5U,
    0xD568U,
    0xA032U,
    0x1A9FU,
};

uint8_t yg_protocol_crc8(const uint8_t *data, size_t length)
{
    uint8_t crc = 0U;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= data[i];
        crc = (uint8_t)((crc << 4U) ^ CRC8_NIBBLE[crc >> 4U]);
        crc = (uint8_t)((crc << 4U) ^ CRC8_NIBBLE[crc >> 4U]);
    }
    return crc;
}

uint16_t yg_protocol_crc16(const uint8_t *data, size_t length)
{
    uint16_t crc = 0xFFFFU;
    for (size_t i = 0U; i < length; ++i)
    {
        crc ^= (uint16_t)data[i] << 8U;
        crc = (uint16_t)((crc << 4U) ^ CRC16_NIBBLE[crc >> 12U]);
        crc = (uint16_t)((crc << 4U) ^ CRC16_NIBBLE[crc >> 12U]);
    }
    return crc;
}
