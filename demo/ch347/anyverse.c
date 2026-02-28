/*
 * FINAL mapping for your 2x MAX7219 8x8 (16x8):
 *   swap=1, flipx=1, flipy=1, transpose=0  (deduced from your calibration feedback)
 *
 * Loop:
 *   fill -> clear -> scroll "anyverse" -> clear -> repeat
 *
 * Build:
 *   gcc -O2 -Wall max7219_anyverse_final.c -o max7219_anyverse_final -lch347
 *
 * Run:
 *   sudo ./max7219_anyverse_final /dev/hidraw1
 *   sudo ./max7219_anyverse_final /dev/hidraw1 --hz 1000000 --intensity 8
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

/* ---- FIXED transforms for your hardware (from your observations) ---- */
static const bool FIX_SWAP = false;   // 关键：关掉 swap
static const bool FIX_FLIPX = true;
static const bool FIX_FLIPY = true;
static const bool FIX_TRANSPOSE = false;

/* scroll direction: right = enter from right, move left */
typedef enum { DIR_RIGHT = 0, DIR_LEFT = 1 } scroll_dir_t;
static scroll_dir_t g_dir = DIR_LEFT;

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

/* ---------------- CH347 SPI init ---------------- */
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

/* ---------------- transforms ---------------- */
static uint8_t bit_reverse8(uint8_t x) {
    x = (x & 0xF0) >> 4 | (x & 0x0F) << 4;
    x = (x & 0xCC) >> 2 | (x & 0x33) << 2;
    x = (x & 0xAA) >> 1 | (x & 0x55) << 1;
    return x;
}

static void apply_transforms(uint8_t in_rows[8], uint8_t out_rows[8]) {
    uint8_t tmp[8];
    memcpy(tmp, in_rows, 8);

    if (FIX_FLIPY) {
        for (int r = 0; r < 8; r++) out_rows[r] = tmp[7 - r];
        memcpy(tmp, out_rows, 8);
    }
    if (FIX_FLIPX) {
        for (int r = 0; r < 8; r++) tmp[r] = bit_reverse8(tmp[r]);
    }
    if (FIX_TRANSPOSE) {
        uint8_t tr[8] = {0};
        for (int y = 0; y < 8; y++) {
            for (int x = 0; x < 8; x++) {
                if (tmp[y] & (1u << x)) tr[x] |= (1u << y);
            }
        }
        memcpy(tmp, tr, 8);
    }
    memcpy(out_rows, tmp, 8);
}

/* Flush two 8x8 modules: left/right are logical. Map to near/far with FIX_SWAP */
static void flush_two_modules(uint8_t left_rows[8], uint8_t right_rows[8]) {
    uint8_t L[8], R[8];
    apply_transforms(left_rows, L);
    apply_transforms(right_rows, R);

    for (int r = 0; r < 8; r++) {
        uint8_t near_val = FIX_SWAP ? R[r] : L[r];
        uint8_t far_val  = FIX_SWAP ? L[r] : R[r];
        (void)max7219_write2_raw((uint8_t)(r + 1), near_val, far_val);
    }
}

static void disp_clear(void) {
    uint8_t z[8] = {0};
    flush_two_modules(z, z);
}
static void disp_fill(void) {
    uint8_t f[8];
    for (int i = 0; i < 8; i++) f[i] = 0xFF;
    flush_two_modules(f, f);
}

/* ---------------- CLEAN 5x7 font (ROWS -> COLS), avoids bit7 pollution ---------------- */
typedef struct { char c; uint8_t row[7]; } glyph5x7r_t;

static const glyph5x7r_t FONT_R[] = {
    { ' ', {0,0,0,0,0,0,0} },

    /* a */
    { 'a', {0x00, 0x0E, 0x01, 0x0F, 0x11, 0x0F, 0x00} },

    /* n */
    { 'n', {0x00, 0x1E, 0x11, 0x11, 0x11, 0x11, 0x00} },

    /* y */
    { 'y', {0x00, 0x11, 0x11, 0x11, 0x0F, 0x01, 0x1E} },

    /* v */
    { 'v', {0x00, 0x11, 0x11, 0x11, 0x0A, 0x0A, 0x04} },

    /* e */
    { 'e', {0x00, 0x0E, 0x11, 0x1F, 0x10, 0x0E, 0x00} },

    /* r */
    { 'r', {0x00, 0x1E, 0x11, 0x10, 0x10, 0x10, 0x00} },

    /* s */
    { 's', {0x00, 0x0F, 0x10, 0x0E, 0x01, 0x1E, 0x00} },
};

static const glyph5x7r_t* font_lookup_r(char c) {
    for (size_t i = 0; i < sizeof(FONT_R)/sizeof(FONT_R[0]); i++) {
        if (FONT_R[i].c == c) return &FONT_R[i];
    }
    return &FONT_R[0];
}

/* Convert one glyph rows-> 5 columns, each col uses bits0..6 only */
static void glyph_rows_to_cols(const uint8_t row[7], uint8_t col_out[5]) {
    for (int x = 0; x < 5; x++) {
        uint8_t col = 0;
        for (int y = 0; y < 7; y++) {
            /* row[y] uses low 5 bits; bit4 is leftmost pixel */
            if (row[y] & (1u << (4 - x))) col |= (1u << y);
        }
        col_out[x] = col; /* guaranteed <= 0x7F */
    }
}

static int text_to_columns(const char *text, uint8_t *out_cols, int max_cols) {
    int n = 0;
    for (const char *p = text; *p; p++) {
        const glyph5x7r_t *g = font_lookup_r(*p);
        uint8_t cols5[5];
        glyph_rows_to_cols(g->row, cols5);
        for (int i = 0; i < 5; i++) {
            if (n >= max_cols) return n;
            out_cols[n++] = cols5[i];
        }
        if (n >= max_cols) return n;
        out_cols[n++] = 0x00; /* spacing */
    }
    return n;
}

/* Build 16x8 frame from column stream */
static void build_frame_16x8(const uint8_t *cols, int cols_len, int offset,
                            uint8_t left_rows[8], uint8_t right_rows[8]) {
    for (int r = 0; r < 8; r++) { left_rows[r] = 0; right_rows[r] = 0; }

    for (int x = 0; x < 16; x++) {
        /* Key fix:
           DIR_RIGHT: src follows screen x (normal)
           DIR_LEFT : src follows reversed screen x, but src itself is still forward in the cols stream
           => motion reverses, text order NOT reversed
        */
        int src = (g_dir == DIR_RIGHT) ? (offset + x) : (offset + (15 - x));

        uint8_t col = 0;
        if (src >= 0 && src < cols_len) col = cols[src];

        for (int y = 0; y < 8; y++) {
            if (col & (1u << y)) {
                if (x < 8) left_rows[y]  |= (uint8_t)(1u << x);
                else       right_rows[y] |= (uint8_t)(1u << (x - 8));
            }
        }
    }
}

static void scroll_text(const char *msg, int frame_us) {
    uint8_t cols[512];
    int cols_len = text_to_columns(msg, cols, (int)sizeof(cols));

    for (int off = -16; off <= cols_len; off++) {
        uint8_t L[8], R[8];
        build_frame_16x8(cols, cols_len, off, L, R);
        flush_two_modules(L, R);
        usleep(frame_us);
    }
}

static void usage(const char *p) {
    printf("Usage:\n");
    printf("  sudo %s /dev/hidrawX [--hz N] [--intensity 0-15] [--dir left|right]\n", p);
}

int main(int argc, char **argv) {
    if (argc < 2) { usage(argv[0]); return 1; }
    const char *devpath = argv[1];

    for (int i = 2; i < argc; i++) {
        if (!strcmp(argv[i], "--hz") && i + 1 < argc) g_hz = atoi(argv[++i]);
        else if (!strcmp(argv[i], "--intensity") && i + 1 < argc) g_intensity = (uint8_t)atoi(argv[++i]);
        else if (!strcmp(argv[i], "--dir") && i + 1 < argc) {
            const char *d = argv[++i];
            if (!strcmp(d, "left")) g_dir = DIR_LEFT;
            else if (!strcmp(d, "right")) g_dir = DIR_RIGHT;
            else { usage(argv[0]); return 1; }
        } else {
            usage(argv[0]);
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

    const char *msg = "anyverse";

    while (1) {
        disp_fill();
        usleep(400 * 1000);

        disp_clear();
        usleep(250 * 1000);

        scroll_text(msg, 80 * 1000);

        disp_clear();
        usleep(350 * 1000);
    }

    CH347CloseDevice(dev.fd);
    return 0;
}