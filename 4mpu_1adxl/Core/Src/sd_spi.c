#include "sd_spi.h"
#include "app_config.h"
#include "hw.h"

/* Команды SD (SPI mode) */
#define CMD0    (0)
#define CMD1    (1)
#define CMD8    (8)
#define CMD9    (9)
#define CMD12   (12)
#define CMD16   (16)
#define CMD17   (17)
#define CMD18   (18)
#define CMD24   (24)
#define CMD25   (25)
#define CMD55   (55)
#define CMD58   (58)
#define ACMD23  (0x80 + 23)
#define ACMD41  (0x80 + 41)

#define CT_SD1    0x02
#define CT_SD2    0x04
#define CT_BLOCK  0x08

enum { E_NONE = 0, E_CMD0 = 1, E_CMD8 = 2, E_ACMD41 = 3, E_CMD58 = 4, E_READ = 5, E_WRITE = 6,
       E_BUSY = 7, E_CMD16 = 8, E_TOKEN = 9 };

static volatile DSTATUS s_stat = STA_NOINIT;
static uint8_t s_type;
static uint32_t s_err;
static uint32_t s_hz;
static uint32_t s_sectors;

static inline void cs_low(void)  { SD_CS_PORT->BSRR = (uint32_t)SD_CS_PIN << 16; }
static inline void cs_high(void) { SD_CS_PORT->BSRR = SD_CS_PIN; }

static uint8_t xchg(uint8_t v)
{
    uint32_t n = 100000u;
    while (!(SPI2->SR & SPI_SR_TXE)) { if (--n == 0u) return 0xFFu; }
    SPI2->DR = v;
    n = 100000u;
    while (!(SPI2->SR & SPI_SR_RXNE)) { if (--n == 0u) return 0xFFu; }
    return (uint8_t)SPI2->DR;
}

static bool spi2_set_speed(uint32_t max_hz)
{
    uint32_t actual = 0;
    uint32_t presc = spi_pick_prescaler(HAL_RCC_GetPCLK1Freq(), max_hz, &actual);
    hspi2.Instance = SPI2;
    hspi2.Init.Mode = SPI_MODE_MASTER;
    hspi2.Init.Direction = SPI_DIRECTION_2LINES;
    hspi2.Init.DataSize = SPI_DATASIZE_8BIT;
    hspi2.Init.CLKPolarity = SPI_POLARITY_LOW;      /* режим 0 */
    hspi2.Init.CLKPhase = SPI_PHASE_1EDGE;
    hspi2.Init.NSS = SPI_NSS_SOFT;
    hspi2.Init.BaudRatePrescaler = presc;
    hspi2.Init.FirstBit = SPI_FIRSTBIT_MSB;
    hspi2.Init.TIMode = SPI_TIMODE_DISABLE;
    hspi2.Init.CRCCalculation = SPI_CRCCALCULATION_DISABLE;
    hspi2.Init.CRCPolynomial = 10;
    if (HAL_SPI_Init(&hspi2) != HAL_OK) {
        return false;
    }
    __HAL_SPI_ENABLE(&hspi2);
    s_hz = actual;
    return true;
}

static bool wait_ready(uint32_t timeout_ms)
{
    uint32_t t0 = HAL_GetTick();
    (void)xchg(0xFF);
    do {
        if (xchg(0xFF) == 0xFFu) {
            return true;
        }
    } while ((uint32_t)(HAL_GetTick() - t0) < timeout_ms);
    return false;
}

static void deselect(void)
{
    cs_high();
    (void)xchg(0xFF);
}

static bool select_card(void)
{
    cs_low();
    (void)xchg(0xFF);
    if (wait_ready(500)) {
        return true;
    }
    deselect();
    s_err = E_BUSY;
    return false;
}

static uint8_t send_cmd(uint8_t cmd, uint32_t arg)
{
    uint8_t res;

    if (cmd & 0x80u) {                       /* ACMD<n> = CMD55 + CMD<n> */
        cmd &= 0x7Fu;
        res = send_cmd(CMD55, 0);
        if (res > 1u) {
            return res;
        }
    }
    if (cmd != CMD12) {
        deselect();
        if (!select_card()) {
            return 0xFFu;
        }
    }
    (void)xchg((uint8_t)(0x40u | cmd));
    (void)xchg((uint8_t)(arg >> 24));
    (void)xchg((uint8_t)(arg >> 16));
    (void)xchg((uint8_t)(arg >> 8));
    (void)xchg((uint8_t)arg);
    uint8_t crc = 0x01u;
    if (cmd == CMD0) crc = 0x95u;            /* CRC обязателен только для CMD0 и CMD8 */
    if (cmd == CMD8) crc = 0x87u;
    (void)xchg(crc);
    if (cmd == CMD12) {
        (void)xchg(0xFF);                    /* пропустить байт-заполнитель после CMD12 */
    }
    uint8_t n = 10;
    do {
        res = xchg(0xFF);
    } while ((res & 0x80u) && --n);
    return res;
}

static bool rx_block(uint8_t *buf, uint32_t len)
{
    uint8_t token;
    uint32_t t0 = HAL_GetTick();
    do {
        token = xchg(0xFF);
    } while (token == 0xFFu && (uint32_t)(HAL_GetTick() - t0) < 200u);
    if (token != 0xFEu) {
        s_err = E_TOKEN;
        return false;
    }
    for (uint32_t i = 0; i < len; i++) {
        buf[i] = xchg(0xFF);
    }
    (void)xchg(0xFF);                        /* CRC, игнорируется */
    (void)xchg(0xFF);
    return true;
}

static bool tx_block(const uint8_t *buf, uint8_t token)
{
    if (!wait_ready(500)) {
        s_err = E_BUSY;
        return false;
    }
    (void)xchg(token);
    if (token != 0xFDu) {
        for (uint32_t i = 0; i < 512u; i++) {
            (void)xchg(buf[i]);
        }
        (void)xchg(0xFF);                    /* CRC-заглушка */
        (void)xchg(0xFF);
        uint8_t resp = xchg(0xFF);
        if ((resp & 0x1Fu) != 0x05u) {       /* data accepted */
            s_err = E_WRITE;
            return false;
        }
    }
    return true;
}

bool sd_init(void)
{
    s_stat = STA_NOINIT;
    s_type = 0;
    s_err = E_NONE;
    s_sectors = 0;

    cs_high();
    if (!spi2_set_speed(SD_INIT_HZ_MAX)) {
        return false;
    }
    for (int i = 0; i < 10; i++) {           /* ≥ 74 тактов при CS = 1 */
        (void)xchg(0xFF);
    }

    uint8_t ty = 0;
    if (send_cmd(CMD0, 0) == 1u) {
        uint32_t t0 = HAL_GetTick();
        if (send_cmd(CMD8, 0x1AAu) == 1u) {                       /* SD v2 */
            uint8_t ocr[4];
            for (int i = 0; i < 4; i++) ocr[i] = xchg(0xFF);
            if (ocr[2] == 0x01u && ocr[3] == 0xAAu) {
                while ((uint32_t)(HAL_GetTick() - t0) < 1000u && send_cmd(ACMD41, 1UL << 30)) {
                }
                if ((uint32_t)(HAL_GetTick() - t0) < 1000u) {
                    if (send_cmd(CMD58, 0) == 0u) {
                        for (int i = 0; i < 4; i++) ocr[i] = xchg(0xFF);
                        ty = (ocr[0] & 0x40u) ? (uint8_t)(CT_SD2 | CT_BLOCK) : CT_SD2;
                    } else {
                        s_err = E_CMD58;
                    }
                } else {
                    s_err = E_ACMD41;
                }
            } else {
                s_err = E_CMD8;
            }
        } else if (send_cmd(ACMD41, 0) <= 1u) {                   /* SD v1 */
            while ((uint32_t)(HAL_GetTick() - t0) < 1000u && send_cmd(ACMD41, 0)) {
            }
            if ((uint32_t)(HAL_GetTick() - t0) < 1000u && send_cmd(CMD16, 512) == 0u) {
                ty = CT_SD1;
            } else {
                s_err = E_CMD16;
            }
        } else {
            s_err = E_ACMD41;                                      /* MMC не поддерживается */
        }
    } else {
        s_err = E_CMD0;
    }
    s_type = ty;

    if (ty) {
        uint8_t csd[16];
        if (send_cmd(CMD9, 0) == 0u && rx_block(csd, 16)) {
            if ((csd[0] >> 6) == 1u) {
                uint32_t cs = csd[9] + ((uint32_t)csd[8] << 8) + ((uint32_t)(csd[7] & 63u) << 16) + 1u;
                s_sectors = cs << 10;
            } else {
                uint32_t n = (uint32_t)((csd[5] & 15u) + ((csd[10] & 128u) >> 7) + ((csd[9] & 3u) << 1) + 2u);
                uint32_t cs = (uint32_t)((csd[8] >> 6) + ((uint32_t)csd[7] << 2) + ((uint32_t)(csd[6] & 3u) << 10) + 1u);
                s_sectors = cs << (n - 9u);
            }
        }
    }
    deselect();

    if (!ty) {
        return false;
    }
    if (!spi2_set_speed(SD_FAST_HZ_MAX)) {
        return false;
    }
    s_stat &= (DSTATUS)~STA_NOINIT;
    return true;
}

uint32_t sd_sector_count(void) { return s_sectors; }
uint32_t sd_spi_hz(void)       { return s_hz; }
uint32_t sd_last_error(void)   { return s_err; }

static DRESULT do_read(uint8_t *buf, uint32_t sect, uint32_t count)
{
    if (!(s_type & CT_BLOCK)) {
        sect *= 512u;
    }
    if (count == 1u) {
        if (send_cmd(CMD17, sect) == 0u && rx_block(buf, 512)) {
            count = 0;
        }
    } else {
        if (send_cmd(CMD18, sect) == 0u) {
            do {
                if (!rx_block(buf, 512)) {
                    break;
                }
                buf += 512;
            } while (--count);
            (void)send_cmd(CMD12, 0);
        }
    }
    deselect();
    if (count) {
        s_err = E_READ;
        return RES_ERROR;
    }
    return RES_OK;
}

static DRESULT do_write(const uint8_t *buf, uint32_t sect, uint32_t count)
{
    if (!(s_type & CT_BLOCK)) {
        sect *= 512u;
    }
    if (count == 1u) {
        if (send_cmd(CMD24, sect) == 0u && tx_block(buf, 0xFEu)) {
            count = 0;
        }
    } else {
        if (s_type & (CT_SD1 | CT_SD2)) {
            (void)send_cmd(ACMD23, count);                        /* предварительное стирание */
        }
        if (send_cmd(CMD25, sect) == 0u) {
            do {
                if (!tx_block(buf, 0xFCu)) {
                    break;
                }
                buf += 512;
            } while (--count);
            if (!tx_block(NULL, 0xFDu)) {                          /* Stop Tran */
                count = 1;
            }
        }
    }
    deselect();
    if (count) {
        s_err = E_WRITE;
        return RES_ERROR;
    }
    return RES_OK;
}

/* ---------- интерфейс для FatFs ---------- */

DSTATUS sd_disk_initialize(void)
{
    return sd_init() ? 0 : STA_NOINIT;
}

DSTATUS sd_disk_status(void)
{
    return s_stat;
}

DRESULT sd_disk_read(BYTE *buff, DWORD sector, UINT count)
{
    if (s_stat & STA_NOINIT) return RES_NOTRDY;
    if (!count) return RES_PARERR;
    return do_read(buff, sector, count);
}

DRESULT sd_disk_write(const BYTE *buff, DWORD sector, UINT count)
{
    if (s_stat & STA_NOINIT) return RES_NOTRDY;
    if (!count) return RES_PARERR;
    return do_write(buff, sector, count);
}

DRESULT sd_disk_ioctl(BYTE cmd, void *buff)
{
    if (s_stat & STA_NOINIT) return RES_NOTRDY;
    DRESULT res = RES_ERROR;
    switch (cmd) {
    case CTRL_SYNC:
        if (select_card()) {
            deselect();
            res = RES_OK;
        }
        break;
    case GET_SECTOR_COUNT:
        *(DWORD *)buff = s_sectors;
        res = s_sectors ? RES_OK : RES_ERROR;
        break;
    case GET_SECTOR_SIZE:
        *(WORD *)buff = 512;
        res = RES_OK;
        break;
    case GET_BLOCK_SIZE:
        *(DWORD *)buff = 1;
        res = RES_OK;
        break;
    default:
        res = RES_PARERR;
        break;
    }
    return res;
}
