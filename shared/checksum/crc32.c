#include "crc32.h"

/* AT32 APP 的参数/镜像 CRC 属于前台计算，在 96 KiB 分区内保留紧凑的逐位循环。 */
#if defined(__CC_ARM) && defined(FIRMWARE_TARGET_AT32_OFF)
#pragma push
#pragma Ospace
#endif

uint32_t Crc32_Compute(const void *data, uint32_t bytes, uint32_t seed)
{
    /* 反射（LSB-first）实现：初值与结果各取反一次，等价 zlib.crc32 的约定。 */
    const uint8_t *p = (const uint8_t *)data;
    uint32_t crc = ~seed;
    while (bytes--)
    {
        crc ^= *p++;
        for (unsigned bit = 0; bit < 8; ++bit)
        {
            crc = (crc >> 1) ^ (0xedb88320U & (0U - (crc & 1U)));
        }
    }
    return ~crc;
}

#if defined(__CC_ARM) && defined(FIRMWARE_TARGET_AT32_OFF)
#pragma pop
#endif
