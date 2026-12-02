"""核对两板真实编码器位宽，以及 AT32 DMA 超时和 MT6835 帧校验。"""

from _bsp_test_support import arguments, production, resources, run_c
from run_position_servo_tests import ROOT


def main() -> None:
    """验证完整角度域、传输收尾、坏帧及事务恢复。"""
    args = arguments(__doc__)
    for board in (1, 2):
        source = r"""
#include <assert.h>
#include <stdint.h>
#include <stddef.h>
#include <stdio.h>
#include <string.h>
#include "bsp_encoder.h"
static unsigned nops;
#define __NOP() (++nops)
#define __IO volatile
"""
        if board == 1:
            source += (
                r"""
static struct {uint32_t BSRR,MODER;} gpio;
static struct {uint32_t SR,DR;} spi;
#define GPIOB (&gpio)
#define SPI2 (&spi)
#define SPI_SR_TXE 2U
#define SPI_SR_RXNE 1U
#define SPI_SR_BSY 128U
"""
                + resources(board)
                + production(board, "encoder_spi", "BspEncoder_Begin", "BspEncoder_ReadAngle")
                + r"""
int main(void) {
    const BspEncoderResolution resolutions[]={BSP_ENCODER_16BIT,BSP_ENCODER_21BIT};
    for(unsigned format=0;format<2;format++) {
    for(unsigned word=0;word<65536;word++) {
        gpio.MODER=0xAAAAAAAA; spi.SR=3; nops=0;
        BspEncoder_Begin();
        assert(gpio.BSRR==(1U<<28) && gpio.MODER==0x2AAAAAAA && spi.DR==0 && nops==2);
        spi.DR=word;
        uint32_t expected=(uint32_t)(word&0x7FFFU)<<(format==0 ? 1U : 6U);
        assert(BspEncoder_ReadAngle(resolutions[format])==expected);
        assert(gpio.BSRR==(1U<<12) && gpio.MODER==0xAAAAAAAA);
    }
    }
    puts("PASS STM32 encoder: 16/21-bit count scaling, full angle domain, CS and MOSI restore");
    return 0;
}
"""
            )
        else:
            encoder_source = (ROOT / "firmware/platform/bsp/mcu/at32f456/encoder_spi.c").read_text(
                encoding="utf-8"
            )
            frames = encoder_source[
                encoder_source.index("#define MT6835_FRAME_WORD_COUNT") : encoder_source.index(
                    "void McuEncoder_Init(void)"
                )
            ]
            source += (
                r"""
static struct {uint32_t clr,scr;} gpio;
typedef struct {uint32_t ctrl2,sts,dt; bool enabled;} FakeSpi;
static FakeSpi spi;
static uint32_t cycles;
uint32_t BspSystem_CycleCount(void) { uint32_t now=cycles; cycles+=32U; return now; }
static void spi_enable(FakeSpi *device, bool enabled) { device->enabled=enabled; }
#define FALSE false
#define TRUE true
static struct {uint32_t clr;} dma;
static struct {uint32_t dtcnt,ctrl;} rx,tx;
#define GPIOB (&gpio)
#define SPI2 (&spi)
#define DMA2 (&dma)
#define DMA2_CHANNEL1 (&rx)
#define DMA2_CHANNEL2 (&tx)
#define SPI_I2S_BF_FLAG 128U
#define __DMB() ((void)0)
"""
                + frames
                + resources(board)
                + production(
                    board,
                    "encoder_spi",
                    "chip_select_delay",
                    "BspEncoder_Begin",
                    "BspEncoder_FrameValid",
                    "BspEncoder_ReadAngle",
                    "BspEncoder_ReadCompletedFrame",
                )
                + r"""
static uint16_t frame_tail(uint32_t angle, uint32_t status)
{
    uint32_t payload=(angle<<3U)|status;
    uint8_t crc=0;
    for (int shift=23;shift>=0;--shift) {
        unsigned bit=(payload>>shift)&1U;
        unsigned top=crc>>7U;
        crc=(uint8_t)(crc<<1U);
        if (bit!=top) { crc^=7U; }
    }
    return (uint16_t)(payload<<8U)|crc;
}

static void receive_frame(uint32_t angle, uint16_t tail)
{
    uint16_t received[3]={0x1234,(uint16_t)(angle>>5U),tail};
    memcpy((void *)&s_encoder_rx,received,sizeof(received));
    rx.dtcnt=0;
}

int main(void) {
    assert(sizeof(Mt6835TxFrame)==6 && sizeof(Mt6835RxFrame)==6);
    assert(offsetof(Mt6835TxFrame,dummy)==2);
    assert(offsetof(Mt6835RxFrame,ignored)==0);
    assert(offsetof(Mt6835RxFrame,angle_high)==2);
    for(unsigned word=0;word<65536;word++) {
        rx.ctrl=tx.ctrl=spi.ctrl2=0x100;spi.sts=0;nops=0;
        BspEncoder_Begin();
        uint16_t transmitted[3];
        memcpy(transmitted,(const void *)&s_encoder_tx,sizeof(transmitted));
        assert(transmitted[0]==0xA003 && transmitted[1]==0 && transmitted[2]==0);
        assert(s_encoder_tx.command==0xA && s_encoder_tx.address==0x003);
        assert(gpio.clr==(1U<<12) && dma.clr==0xFF && rx.dtcnt==3 && tx.dtcnt==3);
        assert(rx.ctrl==0x101 && tx.ctrl==0x101 && spi.ctrl2==0x103 && nops==36);
        uint32_t angle=((uint32_t)word<<5U)|(word&31U);
        uint16_t tail=frame_tail(angle,0U);
        receive_frame(angle,tail);
        assert(s_encoder_rx.ignored==0x1234 && s_encoder_rx.angle_high==word);
        assert(s_encoder_rx.crc==(tail&0xFFU));
        assert(s_encoder_rx.status==((tail>>8)&0x07U));
        assert(s_encoder_rx.angle_low==(tail>>11));
        assert(BspEncoder_ReadAngle(BSP_ENCODER_16BIT)==word);
        assert(BspEncoder_ReadCompletedFrame()==((uint32_t)word<<16U|tail));
        assert(rx.ctrl==0x100 && tx.ctrl==0x100 && spi.ctrl2==0x100);
        assert(gpio.scr==(1U<<12) && nops==72);
    }
    for(uint32_t angle=0;angle<2097152U;angle++) {
        nops=0;
        BspEncoder_Begin();
        uint16_t tail=frame_tail(angle,0U);
        receive_frame(angle,tail);
        assert(BspEncoder_ReadAngle(BSP_ENCODER_21BIT)==angle);
        assert(BspEncoder_ReadCompletedFrame()==((angle>>5U)<<16U|tail));
        assert(rx.ctrl==0x100 && tx.ctrl==0x100 && spi.ctrl2==0x100);
        assert(gpio.scr==(1U<<12) && nops==72);
    }
    BspEncoder_Begin();
    uint16_t corrupt_crc=frame_tail(87213U,0U)^1U;
    receive_frame(87213U,corrupt_crc);
    assert(BspEncoder_ReadAngle(BSP_ENCODER_16BIT)==BSP_ENCODER_ANGLE_INVALID);
    assert(BspEncoder_ReadCompletedFrame()==((87213U>>5U)<<16U|corrupt_crc));

    for(unsigned status=1U;status<8U;++status) {
        BspEncoder_Begin();
        uint16_t tail=frame_tail(87213U,status);
        receive_frame(87213U,tail);
        assert(BspEncoder_ReadAngle(BSP_ENCODER_21BIT)==BSP_ENCODER_ANGLE_INVALID);
        assert(BspEncoder_ReadCompletedFrame()==((87213U>>5U)<<16U|tail));
    }

    /* 模拟 DMA 不完成或 SPI 一直忙，跨 DWT 回绕后仍有界退出并可重试。 */
    for(unsigned scenario=0U;scenario<2U;++scenario) {
        spi.enabled=true;
        cycles=UINT32_MAX-1024U;
        uint32_t started=cycles;
        BspEncoder_Begin();
        if (scenario==1U) { rx.dtcnt=0; spi.sts=SPI_I2S_BF_FLAG; }
        nops=0U; gpio.scr=0;
        assert(BspEncoder_ReadAngle(BSP_ENCODER_16BIT)==BSP_ENCODER_ANGLE_INVALID);
        assert(cycles-started>=3072U && cycles-started<=3104U);
        assert(BspEncoder_ReadCompletedFrame()==UINT32_MAX);
        assert(rx.ctrl==0x100 && tx.ctrl==0x100 && spi.ctrl2==0x100);
        assert(spi.enabled && gpio.scr==(1U<<12) && nops==36U);
        spi.sts=0;
        BspEncoder_Begin();
        receive_frame(87213U,frame_tail(87213U,0U));
        assert(BspEncoder_ReadAngle(BSP_ENCODER_21BIT)==87213U);
    }

    puts("PASS AT32 encoder: full angle domain, CRC/status, wrap-safe DMA/SPI timeout and retry");
    return 0;
}
"""
            )
        run_c(args, f"encoder_{board}", source, board)


if __name__ == "__main__":
    main()
