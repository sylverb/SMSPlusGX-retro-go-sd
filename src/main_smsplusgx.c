/* Standalone SMSPlus GX dynamic core (this repo). Talks to firmware only
 * through gw_firmware_abi_t — see sdk/src/. gw_core_bridge.h must come after
 * the normal firmware-style headers below so their `extern` declarations of
 * common_emu_state / ACTIVE_FILE / ram_start are parsed first. */
#include <odroid_system.h>
#include <string.h>
#include <stdio.h>

#include "gw_lcd.h"
#include "shared.h"
#include "rom_manager.h"
#include "common.h"
#include "main_smsplusgx.h"
#include "appid.h"
#ifndef GNW_DISABLE_COMPRESSION
#include "lzma.h"
#endif
#include "gw_malloc.h"
#include "odroid_overlay.h"

#ifndef HOST_BUILD
#include "gw_core_bridge.h"
#else
#include "host_compat.h"
#endif

#define SMS_WIDTH 256
#define SMS_HEIGHT 192
/* SMS2 extended VDP modes use up to 240 lines; render writes into fb_buffer. */
#define SMS_FB_HEIGHT 240

#define COL_WIDTH   272
#define COL_HEIGHT  208

#define FB_BUFFER_WIDTH  COL_WIDTH
#define FB_BUFFER_HEIGHT SMS_FB_HEIGHT

#define GG_WIDTH 160
#define GG_HEIGHT 144

#define PIXEL_MASK 0x1F
#define PAL_SHIFT_MASK 0x80

static uint16_t palette[32];
static uint32_t palette_spaced[32];


static bool consoleIsGG  = false;
static bool consoleIsSMS = false;
static bool consoleIsCOL = false;
static bool consoleIsSG  = false;

void set_config();
unsigned int crc32_le(unsigned int crc, unsigned char const * buf,unsigned int len);

#ifndef GNW_DISABLE_COMPRESSION
#define SMSROM_RAM_BUFFER_LENGTH (60*1024)
static uint8_t *ROMinRAM_DATA;
#endif

static void blit_console();

static uint8_t sms_engine_from_ext(void)
{
    const char *ext = (ACTIVE_FILE && ACTIVE_FILE->ext) ? ACTIVE_FILE->ext : "";

    if (strcmp(ext, "col") == 0)
        return SMSPLUSGX_ENGINE_COLECO;
    if (strcmp(ext, "sg") == 0)
        return SMSPLUSGX_ENGINE_SG1000;
    return SMSPLUSGX_ENGINE_OTHERS;
}

static int
load_rom_from_flash(uint8_t emu_engine)
{
    /* Cart battery SRAM — AHB heap so RAM_EMU BSS can host YM2413 tables. */
    static uint8 *sram;
    if (sram == NULL) {
        sram = ahb_malloc(0x8000);
        if (sram == NULL) {
            printf("SMS: cart SRAM alloc failed\n");
            return 0;
        }
        memset(sram, 0, 0x8000);
    }
    /* check if it's compressed */

#ifndef GNW_DISABLE_COMPRESSION
#if SD_CARD == 1
#error "Roms compression is not supported on SD Card"
#else
    uint32_t src_size = 0;
    const uint8_t *src = odroid_overlay_cache_file_in_flash_cancellable(ACTIVE_FILE->path, &src_size, false);
    if (src == NULL || src_size == 0) {
        return 0;
    }
    if (strcmp(ACTIVE_FILE->ext, "lzma") == 0)
    {
        /* it can fit in ITC RAM */
        if ((emu_engine == SMSPLUSGX_ENGINE_COLECO) || (emu_engine == SMSPLUSGX_ENGINE_SG1000))
        {
            size_t n_decomp_bytes;
            ROMinRAM_DATA = itc_malloc(SMSROM_RAM_BUFFER_LENGTH);
            n_decomp_bytes = lzma_inflate((uint8 *)ROMinRAM_DATA, SMSROM_RAM_BUFFER_LENGTH, (uint8 *)src, src_size);
            cart.rom = (uint8 *)ROMinRAM_DATA;
            cart.size = (uint32_t)n_decomp_bytes;
        }
    }
    else
    {
        cart.rom = (uint8 *)src;
        cart.size = src_size;
    }
#endif
#else
    /* Do not trust ACTIVE_FILE->size or reset ram_start: run_dynamic_core()
     * already seeds the bump pool past this core's BSS. Measure the file
     * ourselves (fopen/ftell). This core's BSS leaves only ~18 KB free, so
     * almost every SMS/GG ROM goes through flash XIP cache. */
    uint32_t size = 0;
    size_t free_ram = ram_get_free_size();

    FILE *romf = fopen(ACTIVE_FILE->path, "rb");
    if (romf != NULL) {
        fseek(romf, 0, SEEK_END);
        long sz = ftell(romf);
        fclose(romf);
        if (sz > 0)
            size = (uint32_t)sz;
    }
    if (size == 0)
        return 0;

    if (size > free_ram) {
        uint32_t cached = 0;
        /* B cancels the "Caching game…" pass and hot-boots the launcher.
         * Bridge falls back to the non-cancellable slot on old firmware. */
        cart.rom = odroid_overlay_cache_file_in_flash_cancellable(ACTIVE_FILE->path, &cached, false);
        if (cart.rom != NULL && cached != 0)
            size = cached;
    } else {
        uint8_t *dst = ram_malloc(size);
        if (dst != NULL && odroid_overlay_cache_file_in_ram(ACTIVE_FILE->path, dst) == size)
            cart.rom = dst;
        else
            cart.rom = NULL;
    }
    cart.size = size;
#endif

    if (cart.rom == NULL || cart.size == 0) {
        return 0;
    }

    /* Same as smsplus load_rom(): odd number of 512-byte blocks means a
     * copier header is glued on the front. Skip it. Flash XIP is read-only
     * so we advance the pointer rather than memmove. */
    if ((cart.size / 512) & 1) {
        if (cart.size <= 512)
            return 0;
        cart.rom += 512;
        cart.size -= 512;
    }
    /* Mapper math does `page % cart.pages` — pages must be >= 1. */
    cart.sram = sram;
    cart.pages = cart.size / 0x4000;
    if (cart.pages == 0)
        cart.pages = 1;
    cart.crc = crc32_le(0, cart.rom, cart.size);
    cart.loaded = 1;

    if (emu_engine == SMSPLUSGX_ENGINE_COLECO)
    {
        option.console = 6; // Force Coleco
    }
    else if (emu_engine == SMSPLUSGX_ENGINE_SG1000)
    {
        option.console = 5; // Force SG1000
    }
    set_config();
    printf("%s: OK. cart.size=%d, cart.crc=%#010x, mapper=%d\n",
           __func__, (int)cart.size, (unsigned)cart.crc, (int)cart.mapper);

    if (sms.console == CONSOLE_COLECO)
    {
        coleco.rom = (uint8*)ahb_malloc(0x2000); // 8KB bios
        printf("Loading Coleco BIOS %p\n", coleco.rom);
        /* Compose via fopen/fread — odroid_sdcard_read_file is not on the ABI. */
        FILE *bios = fopen("/bios/coleco/coleco.bin", "rb");
        if (bios != NULL) {
            size_t n = fread(coleco.rom, 1, 0x2000, bios);
            fclose(bios);
            if (n != 0x2000)
                printf("Coleco BIOS short read (%u)\n", (unsigned)n);
        } else {
            printf("Coleco BIOS missing at /bios/coleco/coleco.bin\n");
        }
    }
    return 1;
}

extern uint32 glob_bp_lut[0x10000];
#define SAVE_STATE_BUFFER_SIZE (60 * 1024)

static bool SaveState(const char *savePathName)
{
    uint8_t *state_save_buffer = (uint8_t *)glob_bp_lut;
    system_save_state(state_save_buffer);

    FILE *file = fopen(savePathName, "wb");
    if (file == NULL) {
        return false;
    }

    size_t written = fwrite(state_save_buffer, SAVE_STATE_BUFFER_SIZE, 1, file);

    fclose(file);

    if (!written) {
        return false;
    }

    /* restore the contents of _bp_lut */
    render_init();

    return true;
}

static bool LoadState(const char *savePathName)
{
    uint8_t *state_save_buffer = (uint8_t *)glob_bp_lut;

    FILE *file = fopen(savePathName, "rb");
    if (file == NULL) {
        return false;
    }

    size_t read = fread(state_save_buffer, SAVE_STATE_BUFFER_SIZE, 1, file);

    fclose(file);

    if (!read) {
        return false;
    }

    system_load_state((void *)state_save_buffer);
    /* restore the contents of _bp_lut */
    render_init();

    return true;
}

static void *Screenshot()
{
    lcd_wait_for_vblank();

    lcd_clear_active_buffer();
    blit_console();
    return lcd_get_active_buffer();
}

static uint8_t fb_buffer[FB_BUFFER_WIDTH * FB_BUFFER_HEIGHT];

#define CONV(_b0) ((0b11111000000000000000000000&_b0)>>10) | ((0b000001111110000000000&_b0)>>5) | ((0b0000000000011111&_b0))

static void
blit_scale_centered(bitmap_t *bmp, uint16_t *framebuffer)
{
    /* Uniform scale into 320×240, centered with letterboxing when needed. */
    const int src_w = bmp->viewport.w;
    const int src_h = bmp->viewport.h;
    int scaled_w = WIDTH;
    int scaled_h = (src_h * WIDTH) / src_w;
    if (scaled_h > HEIGHT) {
        scaled_h = HEIGHT;
        scaled_w = (src_w * HEIGHT) / src_h;
    }
    const int hpad = (WIDTH - scaled_w) / 2;
    const int vpad = (HEIGHT - scaled_h) / 2;

    if (hpad > 0 || vpad > 0)
        memset(framebuffer, 0, (size_t)WIDTH * HEIGHT * sizeof(uint16_t));

    for (int dy = 0; dy < scaled_h; dy++) {
        int sy = bmp->viewport.y + (dy * src_h) / scaled_h;
        uint8_t *src_row = &bmp->data[sy * bmp->pitch];
        uint16_t *dest_row = &framebuffer[(dy + vpad) * WIDTH + hpad];
        for (int dx = 0; dx < scaled_w; dx++) {
            int sx = bmp->viewport.x + (dx * src_w) / scaled_w;
            dest_row[dx] = CONV(palette_spaced[src_row[sx] & 0x1f]);
        }
    }
}

/* 1:1 copy centered in 320×240 (SCALING_OFF). */
static void
blit_normal(bitmap_t *bmp, uint16_t *framebuffer)
{
    const int src_w = bmp->viewport.w;
    const int src_h = bmp->viewport.h;
    const int hpad = (WIDTH - src_w) / 2;
    const int vpad = (HEIGHT - src_h) / 2;

    if (src_w > WIDTH || src_h > HEIGHT) {
        blit_scale_centered(bmp, framebuffer);
        return;
    }

    memset(framebuffer, 0, (size_t)WIDTH * HEIGHT * sizeof(uint16_t));
    for (int y = 0; y < src_h; y++) {
        uint8_t *src_row = &bmp->data[(y + bmp->viewport.y) * bmp->pitch + bmp->viewport.x];
        uint16_t *dest_row = &framebuffer[(y + vpad) * WIDTH + hpad];
        for (int x = 0; x < src_w; x++)
            dest_row[x] = CONV(palette_spaced[src_row[x] & 0x1f]);
    }
}

/* Classic SMS 5:6 scaler → 320×230 with thin letterbox (SCALING_FIT). */
static void
blit_sms_fit(bitmap_t *bmp, uint16_t *framebuffer)
{
    if (bmp->viewport.w != SMS_WIDTH || bmp->viewport.h != SMS_HEIGHT) {
        blit_scale_centered(bmp, framebuffer);
        return;
    }

    /* 5:6 of 256px → 307 wide ((255/5)*6 + last col), not full 320. */
    const int out_w = ((SMS_WIDTH - 2) / 5 + 1) * 6 + 1;
    const int hpad = (WIDTH - out_w) / 2;
    const int vpad = (HEIGHT - 230) / 2;
    uint32_t block[6 * 5];

    memset(framebuffer, 0, (size_t)WIDTH * HEIGHT * sizeof(uint16_t));

    int y_src = 1;
    int y_dst = 1 + vpad;
    for (; y_src < bmp->viewport.h - 1; y_src += 5, y_dst += 6) {
        int x_src = 0;
        int x_dst = hpad;
        for (; x_src < bmp->viewport.w - 1; x_src += 5, x_dst += 6) {
            for (int y = 0; y < 5; y++) {
                uint8_t *src_row = &bmp->data[(y_src + y + bmp->viewport.y) * bmp->pitch
                                               + bmp->viewport.x];
                uint32_t b0 = palette_spaced[src_row[x_src + 0] & 0x1f];
                uint32_t b1 = palette_spaced[src_row[x_src + 1] & 0x1f];
                uint32_t b2 = palette_spaced[src_row[x_src + 2] & 0x1f];
                uint32_t b3 = palette_spaced[src_row[x_src + 3] & 0x1f];
                uint32_t b4 = palette_spaced[src_row[x_src + 4] & 0x1f];

                block[(y * 6) + 0] = b0;
                block[(y * 6) + 1] = (b0 + b1 + b1 + b1) >> 2;
                block[(y * 6) + 2] = (b1 + b2) >> 1;
                block[(y * 6) + 3] = (b2 + b3) >> 1;
                block[(y * 6) + 4] = (b3 + b3 + b3 + b4) >> 2;
                block[(y * 6) + 5] = b4;
            }

            for (int x = 0; x < 6; x++) {
                uint32_t b0 = block[(0 * 6) + x];
                uint32_t b1 = block[(1 * 6) + x];
                uint32_t b2 = block[(2 * 6) + x];
                uint32_t b3 = block[(3 * 6) + x];
                uint32_t b4 = block[(4 * 6) + x];

                framebuffer[((y_dst + 0) * WIDTH) + x + x_dst] = CONV(b0);
                framebuffer[((y_dst + 1) * WIDTH) + x + x_dst] = CONV((b0 + b1 + b1 + b1) >> 2);
                framebuffer[((y_dst + 2) * WIDTH) + x + x_dst] = CONV((b1 + b2) >> 1);
                framebuffer[((y_dst + 3) * WIDTH) + x + x_dst] = CONV((b2 + b3) >> 1);
                framebuffer[((y_dst + 4) * WIDTH) + x + x_dst] = CONV((b3 + b3 + b3 + b4) >> 2);
                framebuffer[((y_dst + 5) * WIDTH) + x + x_dst] = CONV(b4);
            }
        }

        uint8_t *src_col = &bmp->data[(y_src + bmp->viewport.y) * bmp->pitch
                                       + bmp->viewport.x + x_src];
        uint32_t b0 = palette_spaced[src_col[bmp->pitch * 0] & 0x1f];
        uint32_t b1 = palette_spaced[src_col[bmp->pitch * 1] & 0x1f];
        uint32_t b2 = palette_spaced[src_col[bmp->pitch * 2] & 0x1f];
        uint32_t b3 = palette_spaced[src_col[bmp->pitch * 3] & 0x1f];
        uint32_t b4 = palette_spaced[src_col[bmp->pitch * 4] & 0x1f];

        framebuffer[((y_dst + 0) * WIDTH) + x_dst] = CONV(b0);
        framebuffer[((y_dst + 1) * WIDTH) + x_dst] = CONV((b0 + b1 + b1 + b1) >> 2);
        framebuffer[((y_dst + 2) * WIDTH) + x_dst] = CONV((b1 + b2) >> 1);
        framebuffer[((y_dst + 3) * WIDTH) + x_dst] = CONV((b2 + b3) >> 1);
        framebuffer[((y_dst + 4) * WIDTH) + x_dst] = CONV((b3 + b3 + b3 + b4) >> 2);
        framebuffer[((y_dst + 5) * WIDTH) + x_dst] = CONV(b4);
    }

    y_src = 0;
    y_dst = 0 + vpad;
    for (; y_src < bmp->viewport.h; y_src += 191, y_dst += 228) {
        uint8_t *src_row = &bmp->data[(y_src + bmp->viewport.y) * bmp->pitch + bmp->viewport.x];
        uint16_t *dest_row = &framebuffer[WIDTH * y_dst];
        int x_src = 0;
        int x_dst = hpad;
        for (; x_src < bmp->viewport.w - 1; x_src += 5, x_dst += 6) {
            uint32_t b0 = palette_spaced[src_row[x_src + 0] & 0x1f];
            uint32_t b1 = palette_spaced[src_row[x_src + 1] & 0x1f];
            uint32_t b2 = palette_spaced[src_row[x_src + 2] & 0x1f];
            uint32_t b3 = palette_spaced[src_row[x_src + 3] & 0x1f];
            uint32_t b4 = palette_spaced[src_row[x_src + 4] & 0x1f];

            dest_row[x_dst + 0] = CONV(b0);
            dest_row[x_dst + 1] = CONV((b0 + b1 + b1 + b1) >> 2);
            dest_row[x_dst + 2] = CONV((b1 + b2) >> 1);
            dest_row[x_dst + 3] = CONV((b2 + b3) >> 1);
            dest_row[x_dst + 4] = CONV((b3 + b3 + b3 + b4) >> 2);
            dest_row[x_dst + 5] = CONV(b4);
        }
        dest_row[x_dst] = CONV(palette_spaced[src_row[x_src] & 0x1f]);
    }
}

/* 256×192 → 320×240 via 4:5 integer blocks (SCALING_FULL / CUSTOM). */
static void
blit_sms_full(bitmap_t *bmp, uint16_t *framebuffer)
{
    if (bmp->viewport.w != SMS_WIDTH || bmp->viewport.h != SMS_HEIGHT) {
        blit_scale_centered(bmp, framebuffer);
        return;
    }

    uint32_t block[5 * 5];

    int y_src = 0;
    int y_dst = 0;
    for (; y_src < bmp->viewport.h; y_src += 4, y_dst += 5) {
        int x_src = 0;
        int x_dst = 0;
        for (; x_src < bmp->viewport.w; x_src += 4, x_dst += 5) {
            for (int y = 0; y < 4; y++) {
                uint8_t *src_row = &bmp->data[(y_src + y + bmp->viewport.y) * bmp->pitch
                                               + bmp->viewport.x];
                uint32_t b0 = palette_spaced[src_row[x_src + 0] & 0x1f];
                uint32_t b1 = palette_spaced[src_row[x_src + 1] & 0x1f];
                uint32_t b2 = palette_spaced[src_row[x_src + 2] & 0x1f];
                uint32_t b3 = palette_spaced[src_row[x_src + 3] & 0x1f];

                block[(y * 5) + 0] = b0;
                block[(y * 5) + 1] = (b0 + b1 + b1 + b1) >> 2;
                block[(y * 5) + 2] = (b1 + b2) >> 1;
                block[(y * 5) + 3] = (b2 + b3 + b3 + b3) >> 2;
                block[(y * 5) + 4] = b3;
            }

            for (int x = 0; x < 5; x++) {
                uint32_t b0 = block[(0 * 5) + x];
                uint32_t b1 = block[(1 * 5) + x];
                uint32_t b2 = block[(2 * 5) + x];
                uint32_t b3 = block[(3 * 5) + x];

                framebuffer[((y_dst + 0) * WIDTH) + x + x_dst] = CONV(b0);
                framebuffer[((y_dst + 1) * WIDTH) + x + x_dst] = CONV((b0 + b1 + b1 + b1) >> 2);
                framebuffer[((y_dst + 2) * WIDTH) + x + x_dst] = CONV((b1 + b2) >> 1);
                framebuffer[((y_dst + 3) * WIDTH) + x + x_dst] = CONV((b2 + b3 + b3 + b3) >> 2);
                framebuffer[((y_dst + 4) * WIDTH) + x + x_dst] = CONV(b3);
            }
        }
    }
}

static void
blit_gg(bitmap_t *bmp, uint16_t *framebuffer)
{
    odroid_display_scaling_t scaling = odroid_display_get_scaling_mode();

    if (scaling == ODROID_DISPLAY_SCALING_OFF) {
        blit_normal(bmp, framebuffer);
        return;
    }

    /* Integer 2× / 5:3 fills the panel for standard GG; letterbox otherwise. */
    if (bmp->viewport.w != GG_WIDTH || bmp->viewport.h != GG_HEIGHT) {
        blit_scale_centered(bmp, framebuffer);
        return;
    }

    int y_src = 0;
    int y_dst = 0;
    for (; y_src < bmp->viewport.h; y_src += 3, y_dst += 5) {
        int x_src = 0;
        int x_dst = 0;
        for (; x_src < bmp->viewport.w; x_src += 1, x_dst += 2) {
            uint8_t *src_col = &bmp->data[(y_src + bmp->viewport.y) * bmp->pitch + x_src + bmp->viewport.x];
            uint32_t b0 = palette_spaced[src_col[bmp->pitch * 0] & 0x1f];
            uint32_t b1 = palette_spaced[src_col[bmp->pitch * 1] & 0x1f];
            uint32_t b2 = palette_spaced[src_col[bmp->pitch * 2] & 0x1f];

            framebuffer[((y_dst + 0) * WIDTH) + x_dst] = CONV(b0);
            framebuffer[((y_dst + 1) * WIDTH) + x_dst] = CONV((b0+b1)>>1);
            framebuffer[((y_dst + 2) * WIDTH) + x_dst] = CONV(b1);
            framebuffer[((y_dst + 3) * WIDTH) + x_dst] = CONV((b1+b2)>>1);
            framebuffer[((y_dst + 4) * WIDTH) + x_dst] = CONV(b2);

            framebuffer[((y_dst + 0) * WIDTH) + x_dst + 1] = CONV(b0);
            framebuffer[((y_dst + 1) * WIDTH) + x_dst + 1] = CONV((b0+b1)>>1);
            framebuffer[((y_dst + 2) * WIDTH) + x_dst + 1] = CONV(b1);
            framebuffer[((y_dst + 3) * WIDTH) + x_dst + 1] = CONV((b1+b2)>>1);
            framebuffer[((y_dst + 4) * WIDTH) + x_dst + 1] = CONV(b2);
        }
    }
}

static void
blit_sms(bitmap_t *bmp, uint16_t *framebuffer)
{
    switch (odroid_display_get_scaling_mode()) {
    case ODROID_DISPLAY_SCALING_OFF:
        blit_normal(bmp, framebuffer);
        break;
    case ODROID_DISPLAY_SCALING_FIT:
        blit_sms_fit(bmp, framebuffer);
        break;
    case ODROID_DISPLAY_SCALING_FULL:
    case ODROID_DISPLAY_SCALING_CUSTOM:
    default:
        blit_sms_full(bmp, framebuffer);
        break;
    }
}

void sms_pcm_submit() {
    if (common_emu_sound_loop_is_muted()) {
        return;
    }

    int32_t factor = common_emu_sound_get_volume() / 2; // Divide by 2 to prevent overflow in stereo mixing
    int16_t* sound_buffer = audio_get_active_buffer();
    uint16_t sound_buffer_length = audio_get_buffer_length();

    for (int i = 0; i < sound_buffer_length; i++) {
        /* mix left & right */
        int32_t sample = (sms_snd.output[0][i] + sms_snd.output[1][i]);
        sound_buffer[i] = (sample * factor) >> 8;
    }
}

static void blit_console() {
    pixel_t* curr_framebuffer = lcd_get_active_buffer();
    if (sms.console == CONSOLE_GG)     blit_gg(&bitmap, curr_framebuffer);
    else                               blit_sms(&bitmap, curr_framebuffer);
}

static void blit()
{
    blit_console();
    common_ingame_overlay();
}

static void sms_draw_frame()
{
  static uint32_t lastFPSTime = 0;
  static uint32_t frames = 0;

  uint32_t currentTime = HAL_GetTick();
  uint32_t delta = currentTime - lastFPSTime;

  frames++;

  if (delta >= 1000) {
      int fps = (10000 * frames) / delta;
      printf("FPS: %d.%d, frames %ld, delta %ld ms\n", fps / 10, fps % 10, frames, delta);
      frames = 0;
      lastFPSTime = currentTime;
  }

  render_copy_palette((uint16_t *)palette);
  for (int i = 0; i < 32; i++) {
      uint16_t p = (palette[i] << 8) | (palette[i] >> 8);
      palette_spaced[i] = ((0b1111100000000000 & p) << 10) |
                          ((0b0000011111100000 & p) << 5) |
                          ((0b0000000000011111 & p));
  }

  blit();
  lcd_swap();
}

static void sms_update_keys( odroid_gamepad_state_t* joystick )
{
  uint8 k = 0;

  input.pad[0] = 0x00;
  input.pad[1] = 0x00;
  input.system = 0x00;

  if (joystick->values[ODROID_INPUT_UP])    { input.pad[0] |= INPUT_UP;       k = 1; }
  if (joystick->values[ODROID_INPUT_RIGHT]) { input.pad[0] |= INPUT_RIGHT;    k = 2; }
  if (joystick->values[ODROID_INPUT_DOWN])  { input.pad[0] |= INPUT_DOWN;     k = 3; }
  if (joystick->values[ODROID_INPUT_LEFT])  { input.pad[0] |= INPUT_LEFT;     k = 4; }
  if (joystick->values[ODROID_INPUT_A])     { input.pad[0] |= INPUT_BUTTON2;  k = 5; }
  if (joystick->values[ODROID_INPUT_B])     { input.pad[0] |= INPUT_BUTTON1;  k = 6; }

  if (consoleIsGG)
  {
      if ((joystick->values[ODROID_INPUT_SELECT]) || (joystick->values[ODROID_INPUT_Y]))  input.system |= INPUT_PAUSE;
      if ((joystick->values[ODROID_INPUT_START]) || (joystick->values[ODROID_INPUT_X]))  input.system |= INPUT_START;
  }
  else if (consoleIsCOL)
  {
      // G&W Key      : Coleco
      // Game         : 1
      // Game + Up    : 2
      // Game + Left  : 3
      // Game + Down  : 4
      // Game + Right : 5
      // Game + A     : 6
      // Game + B     : 0
      // Time         : #
      // Time + Up    : *
      // Time + Left  : 9
      // Time + Down  : 8
      // Time + Right : 7
      // Time + A     : 6
      // Time + B     : 5

      coleco.keypad[0] = 0xf0;
      if ((joystick->values[ODROID_INPUT_SELECT]) || (joystick->values[ODROID_INPUT_Y])) coleco.keypad[0] = 11 - k;
      else
      if ((joystick->values[ODROID_INPUT_START]) || (joystick->values[ODROID_INPUT_X]))  coleco.keypad[0] = (1 + k) % 7;
  }
  else { // Default like SMS
      if ((joystick->values[ODROID_INPUT_SELECT]) || (joystick->values[ODROID_INPUT_Y])) input.system |= INPUT_PAUSE;
      if ((joystick->values[ODROID_INPUT_START]) || (joystick->values[ODROID_INPUT_X]))  input.system |= INPUT_START;
  }
}


int
app_main_smsplusgx(uint8_t load_state, uint8_t start_paused, int8_t save_slot)
{
    /* Own the DTCM bump for LUT / FM / audio scratch (~104 KiB). */
    dtc_init();

    if (start_paused) {
        common_emu_state.pause_after_frames = 2;
        odroid_audio_mute(true);
    } else {
        common_emu_state.pause_after_frames = 0;
    }

    odroid_system_init(APPID_CORE, AUDIO_SAMPLE_RATE);
    odroid_system_emu_init(&LoadState, &SaveState, &Screenshot, NULL, NULL, NULL, NULL);

    system_reset_config();
    if (!load_rom_from_flash(sms_engine_from_ext())) {
        printf("SMS: failed to load ROM\n");
        odroid_system_switch_app(0);
        return 0;
    }

    /* Lazy FM: init EMU2413 for SMS so games can probe port $F2, but keep
     * sms.use_fm off until the title writes $F0/$F1 (FM_Update is costly). */
    sms.use_fm = 0;
    option.fm = IS_SMS ? SND_EMU2413 : SND_NONE;

    if (sms.console == CONSOLE_COLECO) {
        bitmap.width  = COL_WIDTH;
        bitmap.height = COL_HEIGHT;
        bitmap.pitch  = bitmap.width;
        bitmap.data   = fb_buffer;
    } else {
        bitmap.width = SMS_WIDTH;
        bitmap.height = SMS_FB_HEIGHT;
        bitmap.pitch = bitmap.width;
        bitmap.data = fb_buffer;
    }

    option.sndrate = AUDIO_SAMPLE_RATE;
    option.overscan = 0;
    option.extra_gg = 0;

    {
        int fps = (sms.display == DISPLAY_NTSC) ? FPS_NTSC : FPS_PAL;
        lcd_set_refresh_rate((uint32_t)fps);
    }

    system_init2();
    system_reset();

    {
        int fps = (sms.display == DISPLAY_NTSC) ? FPS_NTSC : FPS_PAL;
        audio_start_playing((uint16_t)(AUDIO_SAMPLE_RATE / fps));
        common_emu_state.frame_time_10us = (uint16_t)(100000 / fps + 0.5f);
    }

    consoleIsSMS = sms.console == CONSOLE_SMS || sms.console == CONSOLE_SMS2;
    consoleIsGG  = sms.console == CONSOLE_GG || sms.console == CONSOLE_GGMS;
    consoleIsCOL = sms.console == CONSOLE_COLECO;
    consoleIsSG  = sms.console == CONSOLE_SG1000;

    if (load_state) {
        odroid_system_emu_load_state(save_slot);
    } else {
        lcd_clear_buffers();
    }

    odroid_gamepad_state_t joystick;
    odroid_dialog_choice_t options[] = {
            ODROID_DIALOG_CHOICE_LAST
    };
    while (true)
    {
        wdog_refresh();

        bool drawFrame = common_emu_frame_loop();

        odroid_input_read_gamepad(&joystick);
        common_emu_input_loop(&joystick, options, &blit);
        common_emu_input_loop_handle_turbo(&joystick);

        sms_update_keys( &joystick );

        system_frame(!drawFrame);

        if (drawFrame) {
            sms_draw_frame();
        }

        sms_pcm_submit();

        common_emu_sound_sync(false);
    }
}
