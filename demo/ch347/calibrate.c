/*
 * MAX7219 2x8x8 (16x8) calibration patterns via CH347
 *
 * Build:
 *   gcc -O2 -Wall max7219_calibrate_patterns.c -o max7219_calibrate_patterns -lch347
 *
 * Run:
 *   sudo ./max7219_calibrate_patterns /dev/hidraw1
 *
 * What it shows (loops):
 *  0) ALL ON
 *  1) ALL OFF
 *  2) Single dot scans across 16x8 (x fast, then y)
 *  3) Vertical split: LEFT half on, RIGHT half on (alternating)
 *  4) Horizontal split: TOP half on, BOTTOM half on (alternating)
 *  5) Two labels: Left module shows "L" pattern, Right shows "R" pattern (not text, just unique shapes)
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

static const int CS_CSD = 0x80;

typedef enum _CH347FUNCTYPE {
    FUNC_UART = 0,
    FUNC_SPI_I2C_GPIO,
    FUNC_JTAG_GPIO,
    FUNC_SPI_I2C_JTAG_GPIO,
} CH347FUNCTYPE;

struct ch34x {
    int fd;
    CHIP_TYPE chiptype;
    CH347FUNCTYPE functype;
};
static struct ch34x dev;

static int g_hz = 1000000;
static uint8_t g_intensity = 8;

/* ---------------- device detect ---------------- */
static bool choose_func_from_path(const char *pathname) {
    if (!strstr(pathname, "hidraw")) {
        printf("Use HID mode: pass /dev/hidrawX\n");
        return false;
    }

    struct hidraw_devinfo info;
    if (ioctl(dev.fd, HIDIOCGRAWINFO, &info) < 0) {
        perror("HIDIOCGRAWINFO"); return false;
    }
    if (info.vendor != 0x1a86) { printf("Not WCH VID.\n"); return false; }

    if (info.product == 0x55dc) dev.chiptype = CHIP_CH347T;
    else if (info.product == 0x55e5) dev.chiptype = CHIP_CH347F;
    else { printf("Not CH347 HID PID.\n"); return false; }

    char phys[256] = {0};
    if (ioctl(dev.fd, HIDIOCGRAWPHYS(256), phys) < 0) {
        perror("HIDIOCGRAWPHYS"); return false;
    }

    if (dev.chiptype == CHIP_CH347T) {
        dev.functype = (strstr(phys, "input0") ? FUNC_UART : FUNC_SPI_I2C_GPIO);
    } else {
        dev.functype = ((strstr(phys, "input0") || strstr(phys, "input2")) ? FUNC_UART : FUNC_SPI_I2C_GPIO);
    }
    return true;
}

/* ---------------- CH347 SPI init for MAX7219 ---------------- */
static bool spi_init_max7219(void) {
    mSpiCfgS cfg;
    memset(&cfg, 0, sizeof(cfg));
    cfg.iMode = 0;                 // MAX7219: mode0
    cfg.iByteOrder = 1;            // MSB
    cfg.iSpiOutDefaultData = 0x00;
    cfg.iChipSelect = CS_CSD;

    if (!CH347SPI_SetFrequency(dev.fd, (double)g_hz)) return false;
    if (!CH347SPI_Init(dev.fd, &cfg)) return false;
    return true;
}

/* order on wire: far module first, then near module */
static bool max7219_write2_raw(uint8_t reg, uint8_t near_val, uint8_t far_val) {
    uint8_t buf[4] = { reg, far_val, reg, near_val };
    return CH347SPI_WriteRead(dev.fd, false, CS_CSD, 4, buf);
}
static bool max7219_write2_all(uint8_t reg, uint8_t val) {
    return max7219_write2_raw(reg, val, val);
}

static bool max7219_init(void) {
    if (g_intensity > 0x0F) g_intensity = 0x0F;
    if (!max7219_write2_all(0x0F, 0x00)) return false;  // test off
    if (!max7219_write2_all(0x0C, 0x01)) return false;  // shutdown off
    if (!max7219_write2_all(0x09, 0x00)) return false;  // no decode
    if (!max7219_write2_all(0x0B, 0x07)) return false;  // scan limit
    if (!max7219_write2_all(0x0A, g_intensity)) return false; // intensity
    return true;
}

/* ---------------- 16x8 framebuffer flush (NO transforms) ----------------
   This program is meant to OBSERVE your hardware mapping.
   We define logical 16x8: x=0..15 left->right, y=0..7 top->bottom.

   We split into two modules:
     left module = x 0..7  (sent as NEAR by default)
     right module = x 8..15 (sent as FAR by default)
   If your physical chain is opposite, your observation will tell us and we will add swap later.
*/

static void fb_clear(uint16_t rows[8]) {
    for (int y = 0; y < 8; y++) rows[y] = 0;
}

static void fb_set_pixel(uint16_t rows[8], int x, int y, bool on) {
    if (x < 0 || x > 15 || y < 0 || y > 7) return;
    if (on) rows[y] |= (uint16_t)(1u << x);
    else    rows[y] &= (uint16_t)~(1u << x);
}

static void fb_flush(uint16_t rows[8]) {
    for (int y = 0; y < 8; y++) {
        uint8_t left  = (uint8_t)(rows[y] & 0xFF);         // x 0..7
        uint8_t right = (uint8_t)((rows[y] >> 8) & 0xFF);  // x 8..15

        /* Write to modules: right is FAR, left is NEAR (assumption for observation) */
        (void)max7219_write2_raw((uint8_t)(y + 1), left, right);
    }
}

/* helper: show and hold */
static void show_hold(const char *label, uint16_t rows[8], int ms) {
    printf("%s\n", label);
    fflush(stdout);
    fb_flush(rows);
    usleep(ms * 1000);
}

int main(int argc, char **argv) {
    if (argc < 2) {
        printf("Usage: sudo %s /dev/hidrawX [--hz N] [--intensity 0-15]\n", argv[0]);
        return 1;
    }
    const char *devpath = argv[1];

    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--hz") && i + 1 < argc) g_hz = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--intensity") && i + 1 < argc) g_intensity = (uint8_t)atoi(argv[++i]);
        else {
            printf("Unknown arg: %s\n", argv[i]);
            return 1;
        }
    }

    dev.fd = CH347OpenDevice((char*)devpath);
    if (dev.fd < 0) { printf("CH347OpenDevice failed.\n"); return 1; }

    if (!choose_func_from_path(devpath)) { CH347CloseDevice(dev.fd); return 1; }
    if (dev.functype != FUNC_SPI_I2C_GPIO && dev.functype != FUNC_SPI_I2C_JTAG_GPIO) {
        printf("This hidraw is not SPI/I2C/GPIO. Try the other one.\n");
        CH347CloseDevice(dev.fd);
        return 1;
    }

    if (!spi_init_max7219()) { printf("SPI init failed.\n"); CH347CloseDevice(dev.fd); return 1; }
    if (!max7219_init()) { printf("MAX7219 init failed.\n"); CH347CloseDevice(dev.fd); return 1; }

    uint16_t rows[8];

    while (1) {
        /* 0) all on */
        for (int y = 0; y < 8; y++) rows[y] = 0xFFFF;
        show_hold("[0] ALL ON (both modules should be fully lit)", rows, 1200);

        /* 1) all off */
        fb_clear(rows);
        show_hold("[1] ALL OFF (both modules should be blank)", rows, 1200);

        /* 2) single dot scan (x increases left->right, y increases top->bottom) */
        fb_clear(rows);
        show_hold("[2] DOT SCAN: dot should move L->R, then next row", rows, 300);
        for (int y = 0; y < 8; y++) {
            for (int x = 0; x < 16; x++) {
                fb_clear(rows);
                fb_set_pixel(rows, x, y, true);
                fb_flush(rows);
                usleep(90 * 1000);
            }
        }
        usleep(300 * 1000);

        /* 3) vertical split (left half then right half) */
        fb_clear(rows);
        for (int y = 0; y < 8; y++) rows[y] = 0x00FF;   // x0..7 on
        show_hold("[3] LEFT HALF ON (should light the LEFT 8 columns)", rows, 1200);
        for (int y = 0; y < 8; y++) rows[y] = 0xFF00;   // x8..15 on
        show_hold("[3] RIGHT HALF ON (should light the RIGHT 8 columns)", rows, 1200);

        /* 4) horizontal split (top half then bottom half) */
        fb_clear(rows);
        for (int y = 0; y < 4; y++) rows[y] = 0xFFFF;
        for (int y = 4; y < 8; y++) rows[y] = 0x0000;
        show_hold("[4] TOP HALF ON (top 4 rows lit)", rows, 1200);

        fb_clear(rows);
        for (int y = 0; y < 4; y++) rows[y] = 0x0000;
        for (int y = 4; y < 8; y++) rows[y] = 0xFFFF;
        show_hold("[4] BOTTOM HALF ON (bottom 4 rows lit)", rows, 1200);

        /* 5) Unique corner markers */
        fb_clear(rows);
        fb_set_pixel(rows, 0, 0, true);      // top-left
        fb_set_pixel(rows, 15, 0, true);     // top-right
        fb_set_pixel(rows, 0, 7, true);      // bottom-left
        fb_set_pixel(rows, 15, 7, true);     // bottom-right
        show_hold("[5] CORNERS: four corners should be lit", rows, 1500);

        /* 6) Diagonals: main + anti */
        fb_clear(rows);
        for (int i = 0; i < 8; i++) fb_set_pixel(rows, i, i, true);          // left module diagonal
        for (int i = 0; i < 8; i++) fb_set_pixel(rows, 8+i, 7-i, true);      // right module anti-diagonal
        show_hold("[6] DIAGONALS: left shows \\ , right shows /", rows, 1500);
    }

    CH347CloseDevice(dev.fd);
    return 0;
}