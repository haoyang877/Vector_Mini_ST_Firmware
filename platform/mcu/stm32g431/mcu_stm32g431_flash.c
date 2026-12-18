#include "mcu_stm32g431_internal.h"

#include "image_format.h"
#include "image_mailbox.h"

#include <stddef.h>
#include <string.h>

/*
 * [维2] STM32G431CBUx Flash 8B 双字编程与 Bootloader 邮箱/确认驱动（纯冷路径 -Oz 非 LTO）：
 * - 严格执行数据缓存关闭/DCRST 刷新与关相硬拦截，绝不触碰 0x0801F800 生产身份页。
 */

#define G431_FLASH_WAIT_POLLS 1000000U
#define G431_FLASH_KEY1 0x45670123U
#define G431_FLASH_KEY2 0xCDEF89ABU
#define G431_FLASH_ERR_MASK                                                                        \
    (FLASH_SR_OPERR | FLASH_SR_PROGERR | FLASH_SR_WRPERR | FLASH_SR_PGAERR | FLASH_SR_PGSERR |     \
     FLASH_SR_SIZERR | FLASH_SR_MISERR | FLASH_SR_FASTERR | FLASH_SR_RDERR | FLASH_SR_OPTVERR)

static const McuFlashLayout s_flash_layout = {
    .page_size_bytes = G431_FLASH_PAGE_BYTES,
    .write_align_bytes = 8U,
    .factory_page_addr = G431_FLASH_FACTORY_ADDR,
    .factory_page_bytes = G431_FLASH_FACTORY_BYTES,
    .user_page_a_addr = G431_FLASH_USER_A_ADDR,
    .user_page_b_addr = G431_FLASH_USER_B_ADDR,
    .user_page_bytes = G431_FLASH_USER_BYTES,
};

static bool s_flash_blocked = false;

static bool flash_unlock(void)
{
    if ((FLASH->CR & FLASH_CR_LOCK) != 0U)
    {
        FLASH->KEYR = G431_FLASH_KEY1;
        FLASH->KEYR = G431_FLASH_KEY2;
    }
    return (FLASH->CR & FLASH_CR_LOCK) == 0U;
}

static void flash_lock(void)
{
    if ((FLASH->SR & FLASH_SR_BSY) == 0U)
    {
        FLASH->CR |= FLASH_CR_LOCK;
    }
}

static bool flash_wait_ready(void)
{
    if (s_flash_blocked)
    {
        return false;
    }
    uint32_t rem = G431_FLASH_WAIT_POLLS;
    while ((FLASH->SR & FLASH_SR_BSY) != 0U)
    {
        if (--rem == 0U)
        {
            s_flash_blocked = true;
            return false;
        }
    }
    bool ok = (FLASH->SR & G431_FLASH_ERR_MASK) == 0U;
    FLASH->SR = FLASH_SR_EOP | G431_FLASH_ERR_MASK;
    return ok;
}

const McuFlashLayout *Mcu_FlashGetLayout(void)
{
    return &s_flash_layout;
}

const void *Mcu_FlashXipPtr(uint32_t addr)
{
    if (addr < G431_FLASH_FACTORY_ADDR || addr >= G431_FLASH_END_ADDR)
    {
        return NULL;
    }
    return (const void *)(uintptr_t)addr;
}

PlatformStatus Mcu_FlashErasePage(uint32_t page_addr)
{
    uint32_t erase_bytes = 0U;
    if (page_addr == G431_FLASH_FACTORY_ADDR)
    {
        erase_bytes = G431_FLASH_FACTORY_BYTES;
    }
    else if (page_addr == G431_FLASH_USER_A_ADDR || page_addr == G431_FLASH_USER_B_ADDR)
    {
        erase_bytes = G431_FLASH_USER_BYTES;
    }
    else
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (s_flash_blocked)
    {
        return PLAT_ERR_IO;
    }
    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }

    uint32_t key = Mcu_CriticalEnter();
    bool ok = Mcu_PwmIsDisabled(0U) && flash_wait_ready() && flash_unlock();
    if (ok)
    {
        McuG4_AdcStopTriggers();
        uint32_t acr = FLASH->ACR;
        FLASH->ACR = acr & ~FLASH_ACR_DCEN;
        __DSB();
        for (uint32_t off = 0U; ok && off < erase_bytes; off += G431_FLASH_PAGE_BYTES)
        {
            uint32_t page_idx =
                (page_addr + off - G431_FLASH_BASE_ADDR) / G431_FLASH_PAGE_BYTES;
            FLASH->CR =
                (FLASH->CR & ~FLASH_CR_PNB_Msk) | FLASH_CR_PER | (page_idx << FLASH_CR_PNB_Pos);
            FLASH->CR |= FLASH_CR_STRT;
            ok = flash_wait_ready();
        }
        if (!s_flash_blocked)
        {
            FLASH->CR &= ~FLASH_CR_PER;
            FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
            __DSB();
            FLASH->ACR = acr;
            __DSB();
            flash_lock();
            McuG4_AdcStartTriggers();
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
    if (s_flash_blocked || data == NULL || len == 0U || (addr % 8U) != 0U ||
        addr < G431_FLASH_FACTORY_ADDR || addr > G431_FLASH_END_ADDR ||
        len > (size_t)(G431_FLASH_END_ADDR - addr))
    {
        return PLAT_ERR_INVALID_ARG;
    }
    if (__get_IPSR() != 0U)
    {
        return PLAT_ERR_DENIED_STATE;
    }

    uint32_t key = Mcu_CriticalEnter();
    bool ok = Mcu_PwmIsDisabled(0U) && flash_wait_ready() && flash_unlock();
    if (ok)
    {
        McuG4_AdcStopTriggers();
        uint32_t acr = FLASH->ACR;
        FLASH->ACR = acr & ~FLASH_ACR_DCEN;
        __DSB();

        const uint8_t *bytes = (const uint8_t *)data;
        for (size_t off = 0U; ok && off < len; off += 8U)
        {
            uint64_t dw = UINT64_MAX;
            size_t cnt = len - off;
            if (cnt > 8U)
            {
                cnt = 8U;
            }
            memcpy(&dw, bytes + off, cnt);
            FLASH->CR |= FLASH_CR_PG;
            *(volatile uint32_t *)(uintptr_t)(addr + (uint32_t)off) = (uint32_t)dw;
            __ISB();
            *(volatile uint32_t *)(uintptr_t)(addr + (uint32_t)off + 4U) = (uint32_t)(dw >> 32U);
            ok = flash_wait_ready();
            if (!s_flash_blocked)
            {
                FLASH->CR &= ~FLASH_CR_PG;
            }
        }
        if (!s_flash_blocked)
        {
            FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
            __DSB();
            FLASH->ACR = acr;
            __DSB();
            flash_lock();
            ok = ok && (memcmp((const void *)(uintptr_t)addr, data, len) == 0);
            McuG4_AdcStartTriggers();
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
    if (!McuG4_IsLoaderPresent() || !Mcu_PwmIsDisabled(0U))
    {
        return;
    }
    /* 等待 Type 56 READY 回复物理发完再写邮箱复位 */
    uint32_t start = Mcu_TimeMs();
    while (FDCAN1->TXBRP != 0U && (uint32_t)(Mcu_TimeMs() - start) < 20U)
    {
    }
    BootMailboxMessage msg = {.command = YG_BOOT_ENTER, .node = (arg & 0xFFU)};
    uint8_t raw[YGIM_BYTES];
    if (!BootMailbox_Encode(&msg, raw))
    {
        return;
    }
    volatile uint8_t *mailbox = (volatile uint8_t *)(uintptr_t)G431_BOOT_MAILBOX_ADDR;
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
        (const volatile uint8_t *)(uintptr_t)(G431_LOADER_APP_BASE + 0x200U + offset);
    return read_be32_flash(p) == magic && read_be32_flash(p + 4U) == ~magic;
}

void McuG4_ReadUid(uint8_t uid[12])
{
    if (uid == NULL)
    {
        return;
    }
    const volatile uint32_t *words = (const volatile uint32_t *)UID_BASE;
    for (uint32_t w = 0U; w < 3U; ++w)
    {
        uint32_t val = words[w];
        for (uint32_t b = 0U; b < 4U; ++b)
        {
            uid[w * 4U + b] = (uint8_t)(val >> (b * 8U));
        }
    }
}

uint32_t McuG4_ReadImageCrc32(void)
{
    if (!McuG4_IsLoaderPresent())
    {
        return 0U;
    }
    const volatile uint8_t *p =
        (const volatile uint8_t *)(uintptr_t)(G431_LOADER_APP_BASE + 0x200U +
                                              YGI_DESCRIPTOR_CRC_OFFSET);
    return read_be32_flash(p);
}

uint8_t McuG4_GetBootState(void)
{
    if (!McuG4_IsLoaderPresent())
    {
        return 0U;
    }
    bool confirmed = descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) &&
                     descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC) &&
                     descriptor_marker_valid(YGI_CONFIRM_OFFSET, YGI_CONFIRM_MAGIC);
    return confirmed ? 1U : 2U;
}

bool McuG4_ConfirmAppImage(uint32_t version, uint32_t crc32)
{
    if (!McuG4_IsLoaderPresent() || !Mcu_PwmIsDisabled(0U))
    {
        return false;
    }
    const volatile uint8_t *desc =
        (const volatile uint8_t *)(uintptr_t)(G431_LOADER_APP_BASE + 0x200U);
    if (read_be32_flash(desc + 28U) != version ||
        read_be32_flash(desc + YGI_DESCRIPTOR_CRC_OFFSET) != crc32 ||
        !descriptor_marker_valid(YGI_ACTIVATION_OFFSET, YGI_ACTIVATION_MAGIC) ||
        !descriptor_marker_valid(YGI_ATTEMPT_OFFSET, YGI_ATTEMPT_MAGIC))
    {
        return false;
    }
    if (McuG4_GetBootState() == 1U)
    {
        return true;
    }
    uint32_t addr = G431_LOADER_APP_BASE + 0x200U + YGI_CONFIRM_OFFSET;
    if ((uint32_t)(Mcu_TimeMs() - McuG4_TrialStartedMs()) >= 5000U ||
        read_be32_flash((const volatile uint8_t *)(uintptr_t)addr) != UINT32_MAX ||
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
    bool ok = Mcu_PwmIsDisabled(0U) && flash_wait_ready() && flash_unlock();
    if (ok)
    {
        McuG4_AdcStopTriggers();
        uint32_t acr = FLASH->ACR;
        FLASH->ACR = acr & ~FLASH_ACR_DCEN;
        __DSB();
        FLASH->CR |= FLASH_CR_PG;
        *(volatile uint32_t *)(uintptr_t)addr = words[0];
        __ISB();
        *(volatile uint32_t *)(uintptr_t)(addr + 4U) = words[1];
        ok = flash_wait_ready();
        if (!s_flash_blocked)
        {
            FLASH->CR &= ~FLASH_CR_PG;
            FLASH->ACR = (acr & ~FLASH_ACR_DCEN) | FLASH_ACR_DCRST;
            __DSB();
            FLASH->ACR = acr;
            __DSB();
            flash_lock();
            McuG4_AdcStartTriggers();
        }
    }
    Mcu_CriticalExit(key);
    return ok && McuG4_GetBootState() == 1U;
}
