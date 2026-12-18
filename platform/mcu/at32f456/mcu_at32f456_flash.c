#include "mcu_at32f456_internal.h"

#include "image_format.h"
#include "image_mailbox.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] AT32F456CCU7 Flash 5D 分仓擦写与 Bootloader 邮箱/确认驱动（纯冷路径 -Oz 非 LTO）：
 * - 严格限定操作 0x0801C000..0x0801E7FF 参数区与 +0x200 试运行确认字，绝不触碰 0x0801F800 身份页。
 */

#define AT32_FLASH_WAIT_POLLS 1000000U
#define AT32_FLASH_ERR_FLAGS (FLASH_PRGMERR_FLAG | FLASH_EPPERR_FLAG)

static const McuFlashLayout s_flash_layout = {
    .page_size_bytes = AT32_FLASH_SECTOR_BYTES,
    .write_align_bytes = 4U,
    .factory_page_addr = AT32_FLASH_FACTORY_ADDR,
    .factory_page_bytes = AT32_FLASH_FACTORY_BYTES,
    .user_page_a_addr = AT32_FLASH_USER_A_ADDR,
    .user_page_b_addr = AT32_FLASH_USER_B_ADDR,
    .user_page_bytes = AT32_FLASH_USER_BYTES,
};

static bool s_flash_blocked = false;

static bool flash_wait_ready(bool require_odf)
{
    if (s_flash_blocked)
    {
        return false;
    }
    uint32_t polls = AT32_FLASH_WAIT_POLLS;
    while (flash_flag_get(FLASH_OBF_FLAG) != RESET)
    {
        if (--polls == 0U)
        {
            s_flash_blocked = true;
            return false;
        }
    }
    bool ok = flash_flag_get(AT32_FLASH_ERR_FLAGS) == RESET &&
              (!require_odf || flash_flag_get(FLASH_ODF_FLAG) != RESET);
    flash_flag_clear(FLASH_ODF_FLAG | AT32_FLASH_ERR_FLAGS);
    return ok;
}

const McuFlashLayout *Mcu_FlashGetLayout(void)
{
    return &s_flash_layout;
}

const void *Mcu_FlashXipPtr(uint32_t addr)
{
    if (addr < AT32_FLASH_FACTORY_ADDR || addr >= AT32_FLASH_END_ADDR)
    {
        return NULL;
    }
    return (const void *)(uintptr_t)addr;
}

PlatformStatus Mcu_FlashErasePage(uint32_t page_addr)
{
    uint32_t erase_bytes = 0U;
    if (page_addr == AT32_FLASH_FACTORY_ADDR)
    {
        erase_bytes = AT32_FLASH_FACTORY_BYTES;
    }
    else if (page_addr == AT32_FLASH_USER_A_ADDR || page_addr == AT32_FLASH_USER_B_ADDR)
    {
        erase_bytes = AT32_FLASH_USER_BYTES;
    }
    else
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }

    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if (s_flash_blocked)
    {
        return PLAT_ERR_IO;
    }

    uint32_t key = Mcu_CriticalEnter();
    if (!Mcu_PwmIsDisabled(0U))
    {
        Mcu_CriticalExit(key);
        return PLAT_ERR_DENIED_STATE;
    }

    bool ok = flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        McuAt32_AdcStopTriggers();
        for (uint32_t off = 0U; ok && off < erase_bytes; off += AT32_FLASH_SECTOR_BYTES)
        {
            FLASH->ctrl_bit.secers = TRUE;
            FLASH->addr = page_addr + off;
            FLASH->ctrl_bit.erstr = TRUE;
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.secers = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            McuAt32_AdcStartTriggers();
        }
    }
    if (!ok)
    {
        Mcu_PwmDisable(0U);
    }
    Mcu_CriticalExit(key);
    return ok ? PLAT_OK : PLAT_ERR_IO;
}

PlatformStatus Mcu_FlashWrite(uint32_t addr, const void *data, size_t len)
{
    if (data == NULL || len == 0U || (addr & 3U) != 0U || addr < AT32_FLASH_FACTORY_ADDR ||
        addr >= AT32_FLASH_END_ADDR || len > (size_t)(AT32_FLASH_END_ADDR - addr))
    {
        return PLAT_ERR_OUT_OF_RANGE;
    }
    uintptr_t src = (uintptr_t)data;
    if (src >= AT32_FLASH_FACTORY_ADDR && src < AT32_FLASH_END_ADDR)
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }
    if (s_flash_blocked)
    {
        return PLAT_ERR_IO;
    }

    uint32_t key = Mcu_CriticalEnter();
    if (!Mcu_PwmIsDisabled(0U))
    {
        Mcu_CriticalExit(key);
        return PLAT_ERR_DENIED_STATE;
    }

    bool ok = flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        McuAt32_AdcStopTriggers();
        const uint8_t *bytes = (const uint8_t *)data;
        for (size_t off = 0U; ok && off < len; off += 4U)
        {
            uint32_t word = UINT32_MAX;
            size_t cnt = len - off;
            if (cnt > 4U)
            {
                cnt = 4U;
            }
            memcpy(&word, bytes + off, cnt);
            FLASH->ctrl_bit.fprgm = TRUE;
            *(volatile uint32_t *)(uintptr_t)(addr + (uint32_t)off) = word;
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.fprgm = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            ok = ok && (memcmp((const void *)(uintptr_t)addr, data, len) == 0);
            McuAt32_AdcStartTriggers();
        }
    }
    if (!ok)
    {
        Mcu_PwmDisable(0U);
    }
    Mcu_CriticalExit(key);
    return ok ? PLAT_OK : PLAT_ERR_IO;
}

/* ─────────────────────────── Bootloader 邮箱与试运行确认 ─────────────────────────── */

void Mcu_RequestBootloader(uint32_t magic, uint32_t arg)
{
    (void)magic;
    Mcu_PwmDisable(0U);
    if (!McuAt32_IsLoaderPresent() || !Mcu_PwmIsDisabled(0U))
    {
        return;
    }
    /* 等待 Type 56 READY 回复帧物理发送完毕再复位进 Loader，避免主机丢 ACK */
    uint32_t tx_wait_start = Mcu_TimeMs();
    while (CAN1->ctrlstat_bit.tpe && (uint32_t)(Mcu_TimeMs() - tx_wait_start) < 20U)
    {
    }
    BootMailboxMessage msg = {.command = YG_BOOT_ENTER, .node = (arg & 0xFFU)};
    uint8_t raw[YGIM_BYTES];
    if (!BootMailbox_Encode(&msg, raw))
    {
        return;
    }
    volatile uint8_t *mailbox = (volatile uint8_t *)(uintptr_t)AT32_BOOT_MAILBOX_ADDR;
    *(volatile uint32_t *)mailbox = 0U;
    __DMB();
    for (uint32_t i = 4U; i < YGIM_BYTES; ++i)
    {
        mailbox[i] = raw[i];
    }
    __DMB();
    *(volatile uint32_t *)mailbox = YGIM_MAGIC;
    __DSB();
    NVIC_SystemReset();
}

static uint32_t read_be32_flash(const volatile uint8_t *p)
{
    return ((uint32_t)p[0] << 24U) | ((uint32_t)p[1] << 16U) | ((uint32_t)p[2] << 8U) |
           (uint32_t)p[3];
}

static bool descriptor_marker_valid(uint32_t offset, uint32_t magic)
{
    const volatile uint8_t *p =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U + offset);
    return read_be32_flash(p) == magic && read_be32_flash(p + 4U) == ~magic;
}

void McuAt32_ReadUid(uint8_t uid[12])
{
    if (uid == NULL)
    {
        return;
    }
    const volatile uint32_t *words = (const volatile uint32_t *)0x1FFFF7E8U;
    for (uint32_t w = 0U; w < 3U; ++w)
    {
        uint32_t val = words[w];
        for (uint32_t b = 0U; b < 4U; ++b)
        {
            uid[w * 4U + b] = (uint8_t)(val >> (b * 8U));
        }
    }
}

uint32_t McuAt32_ReadImageCrc32(void)
{
    if (!McuAt32_IsLoaderPresent())
    {
        return 0U;
    }
    const volatile uint8_t *p =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U +
                                              YGI_DESCRIPTOR_CRC_OFFSET);
    return read_be32_flash(p);
}

uint8_t McuAt32_GetBootState(void)
{
    if (!McuAt32_IsLoaderPresent())
    {
        return 0U; /* Standalone */
    }
    bool confirmed = descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) &&
                     descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC) &&
                     descriptor_marker_valid(YGI_CONFIRM_OFFSET, YGI_CONFIRM_MAGIC);
    return confirmed ? 1U : 2U; /* 1=ConfirmedApp, 2=TrialApp */
}

bool McuAt32_ConfirmAppImage(uint32_t version, uint32_t crc32)
{
    if (!McuAt32_IsLoaderPresent() || !Mcu_PwmIsDisabled(0U))
    {
        return false;
    }
    const volatile uint8_t *desc =
        (const volatile uint8_t *)(uintptr_t)(AT32_LOADER_APP_BASE + 0x200U);
    if (read_be32_flash(desc + 28U) != version ||
        read_be32_flash(desc + YGI_DESCRIPTOR_CRC_OFFSET) != crc32 ||
        !descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) ||
        !descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC))
    {
        return false;
    }
    if (McuAt32_GetBootState() == 1U)
    {
        return true;
    }
    uint32_t addr = AT32_LOADER_APP_BASE + 0x200U + YGI_CONFIRM_OFFSET;
    if (read_be32_flash((const volatile uint8_t *)(uintptr_t)addr) != UINT32_MAX ||
        read_be32_flash((const volatile uint8_t *)(uintptr_t)(addr + 4U)) != UINT32_MAX)
    {
        return false;
    }
    uint8_t raw[8];
    for (uint32_t i = 0U; i < 4U; ++i)
    {
        raw[i] = (uint8_t)(YGI_CONFIRM_MAGIC >> (24U - i * 8U));
        raw[i + 4U] = (uint8_t)(~YGI_CONFIRM_MAGIC >> (24U - i * 8U));
    }
    uint32_t words[2];
    memcpy(words, raw, sizeof(words));

    uint32_t key = Mcu_CriticalEnter();
    bool ok = Mcu_PwmIsDisabled(0U) && flash_wait_ready(false);
    if (ok)
    {
        flash_unlock();
        ok = !FLASH->ctrl_bit.oplk;
    }
    if (ok)
    {
        McuAt32_AdcStopTriggers();
        for (uint32_t i = 0U; ok && i < 2U; ++i)
        {
            FLASH->ctrl_bit.fprgm = TRUE;
            *(volatile uint32_t *)(uintptr_t)(addr + i * 4U) = words[i];
            ok = flash_wait_ready(true);
            if (!s_flash_blocked)
            {
                FLASH->ctrl_bit.fprgm = FALSE;
            }
        }
        if (!s_flash_blocked)
        {
            flash_lock();
            McuAt32_AdcStartTriggers();
        }
    }
    Mcu_CriticalExit(key);
    return ok && McuAt32_GetBootState() == 1U;
}
