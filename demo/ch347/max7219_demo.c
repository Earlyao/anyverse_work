/*
 * MAX7219 LED matrix demo via CH347 (SPI over HID or ch34x_pis)
 *
 * Build:
 *   gcc -O2 -Wall max7219_demo.c -o max7219_demo -lch347
 *
 * Run (HID mode recommended):
 *   sudo ./max7219_demo /dev/hidraw1 --chains 1
 *   sudo ./max7219_demo /dev/hidraw1 --chains 2
 *
 * Notes:
 * - Wiring: CH347 mo->DIN, sck->CLK, csd->CS/LOAD, GND common, VCC usually 5V
 * - MAX7219 uses SPI mode 0 (CPOL=0, CPHA=0), MSB first
 */

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdbool.h>
#include <stdint.h>
#include <unistd.h>
#include <sys/ioctl.h>
#include <linux/hidraw.h>

#include "ch347_lib.h"

typedef enum _CH347FUNCTYPE {
    FUNC_UART = 0,
    FUNC_SPI_I2C_GPIO,
    FUNC_JTAG_GPIO,
    FUNC_SPI_I2C_JTAG_GPIO,
} CH347FUNCTYPE;

struct ch34x {
    int fd;
    CHIP_TYPE chiptype;
    uint32_t dev_id;
    CH347FUNCTYPE functype;
};

static struct ch34x dev;

static bool show_devmsg_and_choose_func(const char *pathname) {
    char buf[256];
    int ret;
    struct hidraw_devinfo info;

    printf("Library version: %s\n", CH347GetLibInfo());

    if (strstr(pathname, "tty")) {
        dev.functype = FUNC_UART;
        printf("Device function: UART\n");
        return true;
    }

    if (strstr(pathname, "hidraw")) {
        ret = ioctl(dev.fd, HIDIOCGRAWNAME(256), buf);
        if (ret < 0) { perror("HIDIOCGRAWNAME"); return false; }
        printf("Raw Name: %s\n", buf);

        ret = ioctl(dev.fd, HIDIOCGRAWINFO, &info);
        if (ret < 0) { perror("HIDIOCGRAWINFO"); return false; }
        printf("Raw Info: vendor=0x%04hx product=0x%04hx\n", info.vendor, info.product);

        if (info.vendor != 0x1a86) {
            printf("Not WCH VID.\n");
            return false;
        }
        if (info.product == 0x55dc) dev.chiptype = CHIP_CH347T;
        else if (info.product == 0x55e5) dev.chiptype = CHIP_CH347F;
        else {
            printf("Not a known CH347 HID PID.\n");
            return false;
        }

        ret = ioctl(dev.fd, HIDIOCGRAWPHYS(256), buf);
        if (ret < 0) { perror("HIDIOCGRAWPHYS"); return false; }
        printf("Raw Phys: %s\n", buf);

        /* 与你原 demo 一致：CH347T input0 通常是 UART，另一个 input1 是 SPI/I2C/GPIO */
        if (dev.chiptype == CHIP_CH347T) {
            if (strstr(buf, "input0")) {
                dev.functype = FUNC_UART;
                printf("Device function: UART (hid input0)\n");
            } else {
                dev.functype = FUNC_SPI_I2C_GPIO;
                printf("Device function: SPI+I2C+GPIO (hid input1)\n");
            }
        } else {
            /* CH347F 更复杂，这里沿用原逻辑的简化版 */
            if (strstr(buf, "input0") || strstr(buf, "input2")) {
                dev.functype = FUNC_UART;
                printf("Device function: UART\n");
            } else {
                dev.functype = FUNC_SPI_I2C_GPIO;
                printf("Device function: SPI+I2C+GPIO\n");
            }
        }
        return true;
    }

    if (strstr(pathname, "ch34x_pis")) {
        char ver[100] = {0};
        if (!CH34x_GetDriverVersion(dev.fd, ver)) {
            printf("CH34x_GetDriverVersion failed.\n");
            return false;
        }
        printf("Driver version: %s\n", ver);

        if (!CH34x_GetChipType(dev.fd, &dev.chiptype)) {
            printf("CH34x_GetChipType failed.\n");
            return false;
        }

        if (!CH34X_GetDeviceID(dev.fd, &dev.dev_id)) {
            printf("CH34X_GetDeviceID failed.\n");
            return false;
        }
        uint16_t vendor = (uint16_t)dev.dev_id;
        uint16_t product = (uint16_t)(dev.dev_id >> 16);
        printf("Vendor ID: 0x%04x, Product ID: 0x%04x\n", vendor, product);

        /* 原 demo 的功能判断 */
        if (product == 0x55db) dev.functype = FUNC_SPI_I2C_GPIO;
        else if (product == 0x55dd) dev.functype = FUNC_JTAG_GPIO;
        else if (product == 0x55de || product == 0x55e7) dev.functype = FUNC_SPI_I2C_JTAG_GPIO;
        else dev.functype = FUNC_SPI_I2C_GPIO;

        printf("Device function: SPI/I2C/... via ch34x_pis\n");
        return true;
    }

    printf("Unknown device path type.\n");
    return false;
}

/* ---------------- MAX7219 helpers ---------------- */

/* CH347 的 iChipSelect：你 demo 里用 0x80 表示 CSD/CS0 */
static const int CS_CSD = 0x80;

/* 级联个数（1 或 2） */
static int g_chains = 1;

/* SPI init for MAX7219 */
static bool ch347_spi_init_for_max7219(int hz) {
    bool ret;
    mSpiCfgS cfg;
    memset(&cfg, 0, sizeof(cfg));

    /* MAX7219: SPI mode 0, MSB first */
    cfg.iMode = 0;              /* mode0 */
    cfg.iByteOrder = 1;         /* 1=MSB (按你 demo 的写法) */
    cfg.iSpiOutDefaultData = 0x00;
    cfg.iChipSelect = CS_CSD;

    ret = CH347SPI_SetFrequency(dev.fd, (double)hz);
    if (!ret) {
        printf("Failed to set SPI frequency.\n");
        return false;
    }
    ret = CH347SPI_Init(dev.fd, &cfg);
    if (!ret) {
        printf("Failed to init SPI interface.\n");
        return false;
    }
    return true;
}

/* 发送一帧：对级联 N 块，发送 N 组 (reg,val)，顺序：远端→近端 */
static bool max7219_write_all(uint8_t reg, uint8_t val) {
    uint8_t buf[2 * 2]; /* 最多支持 2 块；你要更多我再给你扩展 */
    int len = 2 * g_chains;

    if (g_chains == 1) {
        buf[0] = reg; buf[1] = val;
    } else if (g_chains == 2) {
        /* 模块2 + 模块1（级联移位链规则） */
        buf[0] = reg; buf[1] = val;  /* far */
        buf[2] = reg; buf[3] = val;  /* near */
    } else {
        printf("Unsupported chains=%d (only 1 or 2)\n", g_chains);
        return false;
    }

    /* 用 WriteRead 最简单：发出去同时回读覆盖 buf，但我们不关心回读 */
    if (!CH347SPI_WriteRead(dev.fd, false, CS_CSD, len, buf)) {
        printf("CH347SPI_WriteRead failed.\n");
        return false;
    }
    return true;
}

/* 只更新某一块（1=近端第一块，2=远端第二块）；其余块写 NO-OP */
static bool max7219_write_one(int which, uint8_t reg, uint8_t val) {
    /* MAX7219 没有官方 NO-OP 寄存器，但常见做法是 reg=0x00 作为 no-op（很多模块/实现兼容） */
    const uint8_t NOP = 0x00;
    uint8_t buf[4];
    int len = 2 * g_chains;

    if (g_chains == 1) {
        (void)which;
        buf[0] = reg; buf[1] = val;
        return CH347SPI_WriteRead(dev.fd, false, CS_CSD, 2, buf);
    }

    if (g_chains == 2) {
        /* 发送顺序：模块2(远) 在前，模块1(近) 在后 */
        if (which == 1) {
            buf[0] = NOP; buf[1] = 0x00;   /* far no-op */
            buf[2] = reg; buf[3] = val;    /* near write */
        } else if (which == 2) {
            buf[0] = reg; buf[1] = val;    /* far write */
            buf[2] = NOP; buf[3] = 0x00;   /* near no-op */
        } else {
            printf("which must be 1 or 2\n");
            return false;
        }
        return CH347SPI_WriteRead(dev.fd, false, CS_CSD, len, buf);
    }

    printf("Unsupported chains=%d\n", g_chains);
    return false;
}

static bool max7219_init(uint8_t intensity_0_15) {
    if (intensity_0_15 > 0x0F) intensity_0_15 = 0x0F;

    /* init sequence */
    if (!max7219_write_all(0x0F, 0x00)) return false;               /* display test off */
    if (!max7219_write_all(0x0C, 0x01)) return false;               /* shutdown off */
    if (!max7219_write_all(0x09, 0x00)) return false;               /* decode mode off */
    if (!max7219_write_all(0x0B, 0x07)) return false;               /* scan limit = 7 (8 digits/rows) */
    if (!max7219_write_all(0x0A, intensity_0_15)) return false;      /* intensity */
    return true;
}

static bool max7219_clear_all(void) {
    for (uint8_t row = 1; row <= 8; row++) {
        if (!max7219_write_all(row, 0x00)) return false;
    }
    return true;
}

static bool max7219_fill_all(void) {
    for (uint8_t row = 1; row <= 8; row++) {
        if (!max7219_write_all(row, 0xFF)) return false;
    }
    return true;
}

/* 简单动画：对两块分别做“对角线” */
static void demo_animation(void) {
    max7219_clear_all();
    for (int step = 0; step < 8; step++) {
        uint8_t v = (uint8_t)(1u << step);
        if (g_chains == 1) {
            max7219_write_all((uint8_t)(step + 1), v);
        } else {
            /* near 画 \ ，far 画 / */
            max7219_write_one(1, (uint8_t)(step + 1), v);
            max7219_write_one(2, (uint8_t)(step + 1), (uint8_t)(1u << (7 - step)));
        }
        usleep(120 * 1000);
    }
    usleep(300 * 1000);
    max7219_clear_all();
}

static void usage(const char *p) {
    printf("Usage:\n");
    printf("  sudo %s <device> [--chains 1|2] [--hz <freq>] [--intensity 0-15]\n", p);
    printf("Examples:\n");
    printf("  sudo %s /dev/hidraw1 --chains 1\n", p);
    printf("  sudo %s /dev/hidraw1 --chains 2 --hz 1000000 --intensity 8\n", p);
}

int main(int argc, char **argv) {
    if (argc < 2) { usage(argv[0]); return 1; }

    const char *devpath = argv[1];
    int hz = 1000000;          /* 1MHz for bring-up */
    uint8_t intensity = 8;

    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--chains") && i + 1 < argc) {
            g_chains = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--hz") && i + 1 < argc) {
            hz = atoi(argv[++i]);
        } else if (!strcmp(argv[i], "--intensity") && i + 1 < argc) {
            intensity = (uint8_t)atoi(argv[++i]);
        } else {
            usage(argv[0]);
            return 1;
        }
    }

    dev.fd = CH347OpenDevice((char*)devpath);
    if (dev.fd < 0) {
        printf("CH347OpenDevice failed for %s\n", devpath);
        return 1;
    }
    printf("Open device %s succeed, fd=%d\n", devpath, dev.fd);

    if (!show_devmsg_and_choose_func(devpath)) {
        CH347CloseDevice(dev.fd);
        return 1;
    }
    if (!(dev.functype == FUNC_SPI_I2C_GPIO || dev.functype == FUNC_SPI_I2C_JTAG_GPIO)) {
        printf("This interface is not SPI/I2C/GPIO. Try the other hidraw (e.g. /dev/hidraw1).\n");
        CH347CloseDevice(dev.fd);
        return 1;
    }

    if (strstr(devpath, "ch34x_pis")) {
        /* 可选：按你原 demo 设置超时 */
        if (!CH34xSetTimeout(dev.fd, 2000, 2000)) {
            printf("CH34xSetTimeout failed.\n");
            CH347CloseDevice(dev.fd);
            return 1;
        }
    }

    if (!ch347_spi_init_for_max7219(hz)) {
        CH347CloseDevice(dev.fd);
        return 1;
    }
    printf("SPI init ok: mode0, %d Hz, chains=%d\n", hz, g_chains);

    if (!max7219_init(intensity)) {
        printf("MAX7219 init failed.\n");
        CH347CloseDevice(dev.fd);
        return 1;
    }
    printf("MAX7219 init ok.\n");

    /* bring-up test */
    max7219_fill_all();
    usleep(1000 * 1000);
    max7219_clear_all();
    usleep(300 * 1000);

    demo_animation();

    CH347CloseDevice(dev.fd);
    printf("Done.\n");
    return 0;
}