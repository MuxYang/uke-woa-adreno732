/*
 * Host unit test (ASan + UBSan) for WDDM 2.7 display rotation helpers & 32x32 tiled rotator.
 */
#include <assert.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#include "../src/disp_rotate.h"

static uint32_t g_tile[32][32];

static uint32_t make_px(uint32_t x, uint32_t y)
{
    return 0xFF000000u | ((y & 0xFFFu) << 12) | (x & 0xFFFu);
}

static void test_enum_and_cofunc(void)
{
    /* Base values */
    assert(a740_rot_normalize(0u) == A740_ROT_IDENTITY);
    assert(a740_rot_normalize(1u) == A740_ROT_IDENTITY);
    assert(a740_rot_normalize(2u) == A740_ROT_90);
    assert(a740_rot_normalize(3u) == A740_ROT_180);
    assert(a740_rot_normalize(4u) == A740_ROT_270);
    assert(a740_rot_normalize(255u) == A740_ROT_IDENTITY);
    /* Offset variants (5..16) */
    assert(a740_rot_normalize(5u) == A740_ROT_IDENTITY);
    assert(a740_rot_normalize(6u) == A740_ROT_90);
    assert(a740_rot_normalize(7u) == A740_ROT_180);
    assert(a740_rot_normalize(8u) == A740_ROT_270);

    /* Cofunctional source mode masks (bdd_dmm.cxx: native landscape source mode across all rotations) */
    assert(a740_rot_source_mode_mask(A740_ROT_UNPINNED) == A740_SRC_MODE_LANDSCAPE);
    assert(a740_rot_source_mode_mask(A740_ROT_UNINITIALIZED) == A740_SRC_MODE_LANDSCAPE);
    assert(a740_rot_source_mode_mask(A740_ROT_IDENTITY) == A740_SRC_MODE_LANDSCAPE);
    assert(a740_rot_source_mode_mask(A740_ROT_180) == A740_SRC_MODE_LANDSCAPE);
    assert(a740_rot_source_mode_mask(A740_ROT_90) == A740_SRC_MODE_LANDSCAPE);
    assert(a740_rot_source_mode_mask(A740_ROT_270) == A740_SRC_MODE_LANDSCAPE);

    /* Cofunctional rotation support masks (all 4 rotations cofunctional with native panel mode) */
    assert(a740_rot_support_mask(0, 0, 0) == A740_ROT_SUP_ALL);
    assert(a740_rot_support_mask(1, 3048, 2032) == A740_ROT_SUP_ALL);
    assert(a740_rot_support_mask(1, 2032, 3048) == A740_ROT_SUP_ALL);

    /* Pre-rotated vs unrotated detection */
    assert(a740_rot_needs_sw_transform(A740_ROT_IDENTITY, 3048, 2032, 3048, 2032) == 0u);
    assert(a740_rot_needs_sw_transform(A740_ROT_90, 2032, 3048, 3048, 2032) == A740_ROT_90);
    assert(a740_rot_needs_sw_transform(A740_ROT_270, 2032, 3048, 3048, 2032) == A740_ROT_270);
    /* DWM pre-rotated into panel landscape dimensions -> zero-copy direct flip for all 4 angles */
    assert(a740_rot_needs_sw_transform(A740_ROT_90, 3048, 2032, 3048, 2032) == 0u);
    assert(a740_rot_needs_sw_transform(A740_ROT_180, 3048, 2032, 3048, 2032) == 0u);
    assert(a740_rot_needs_sw_transform(A740_ROT_270, 3048, 2032, 3048, 2032) == 0u);
}

static void test_rot_exact(uint32_t fb_w, uint32_t fb_h, uint32_t rot)
{
    uint32_t src_w = (rot == A740_ROT_180) ? fb_w : fb_h;
    uint32_t src_h = (rot == A740_ROT_180) ? fb_h : fb_w;
    uint32_t src_pitch = (src_w + 5u) * 4u; /* non-trivial stride padding */
    uint32_t fb_pitch  = (fb_w + 3u) * 4u;

    uint8_t *src = (uint8_t *)calloc((size_t)src_h, src_pitch);
    uint8_t *dst = (uint8_t *)calloc((size_t)fb_h, fb_pitch);
    uint8_t *sh  = (uint8_t *)calloc((size_t)fb_h, fb_pitch);
    assert(src && dst && sh);

    for (uint32_t sy = 0; sy < src_h; sy++) {
        uint32_t *row = (uint32_t *)(src + (size_t)sy * src_pitch);
        for (uint32_t sx = 0; sx < src_w; sx++) {
            row[sx] = make_px(sx, sy);
        }
    }

    uint32_t spans1 = a740_rot_blit_32x32(
        rot, src, src_w, src_h, src_pitch,
        dst, sh, fb_w, fb_h, fb_pitch,
        1, 0, 0, NULL, NULL, NULL, g_tile);
    assert(spans1 > 0u);

    /* Second identical pass with force_all=0 must skip every tile row */
    uint32_t spans2 = a740_rot_blit_32x32(
        rot, src, src_w, src_h, src_pitch,
        dst, sh, fb_w, fb_h, fb_pitch,
        0, 0, 0, NULL, NULL, NULL, g_tile);
    assert(spans2 == 0u);

    /* Verify every single pixel matches Microsoft KMDOD rotation equations */
    for (uint32_t py = 0; py < fb_h; py++) {
        const uint32_t *drow = (const uint32_t *)(dst + (size_t)py * fb_pitch);
        for (uint32_t px = 0; px < fb_w; px++) {
            uint32_t sx, sy;
            if (rot == A740_ROT_90) {
                sx = (fb_h - 1u) - py;
                sy = px;
            } else if (rot == A740_ROT_270) {
                sx = py;
                sy = (fb_w - 1u) - px;
            } else {
                sx = (fb_w - 1u) - px;
                sy = (fb_h - 1u) - py;
            }
            assert(drow[px] == make_px(sx, sy));
        }
    }

    /* Modify 1 pixel and verify only 1 tile-row is rewritten */
    ((uint32_t *)(src + (size_t)7u * src_pitch))[11u] = 0xFF123456u;
    uint32_t spans3 = a740_rot_blit_32x32(
        rot, src, src_w, src_h, src_pitch,
        dst, sh, fb_w, fb_h, fb_pitch,
        0, 0, 0, NULL, NULL, NULL, g_tile);
    assert(spans3 == 1u);

    free(src);
    free(dst);
    free(sh);
}

static void test_rgba_and_lut(void)
{
    uint32_t lut_r[256], lut_g[256], lut_b[256];
    for (uint32_t i = 0; i < 256u; i++) {
        lut_r[i] = (255u - i) << 16;
        lut_g[i] = i << 8;
        lut_b[i] = (i >> 1);
    }
    uint32_t src_px[4] = { 0xFF112233u, 0xFF445566u, 0xFF778899u, 0xFFAABBCCu }; /* 2x2 RGBA: R=0x33,G=0x22,B=0x11 */
    uint32_t dst_px[4] = { 0 };
    a740_rot_blit_32x32(
        A740_ROT_90, (const uint8_t *)src_px, 2u, 2u, 8u,
        (uint8_t *)dst_px, NULL, 2u, 2u, 8u,
        1, 1, 1, lut_r, lut_g, lut_b, g_tile);
    /* Logical (0,0) = 0xFF112233 (R=0x33,G=0x22,B=0x11) -> physical (px=0, py=1) = dst_px[2] */
    uint32_t expected = 0xFF000000u | ((255u - 0x33u) << 16) | (0x22u << 8) | (0x11u >> 1);
    assert(dst_px[2] == expected);
}

static void test_scaled_pointer(void)
{
    const uint32_t modes[][2] = {{3048,2032}, {2560,1706}, {1920,1280}};
    for (uint32_t rot = 1; rot <= 4; ++rot) {
        int swap = a740_rot_is_portrait(rot);
        for (size_t i = 0; i < sizeof(modes)/sizeof(modes[0]); ++i) {
            A740_VIEWPORT v = a740_viewport(modes[i][swap], modes[i][!swap], 3048, 2032, rot);
            assert(!v.x && !v.y && v.w == 3048 && v.h == 2032);
        }
        /* Pre-rotated DWM and unrotated applications must agree. */
        assert(!a740_rot_needs_sw_transform(rot, 1920, 1080, 3048, 2032));
        uint32_t sw = swap ? 1080 : 1920, sh = swap ? 1920 : 1080;
        A740_VIEWPORT v = a740_viewport(sw, sh, 3048, 2032, rot);
        assert(v.x == 0 && v.y == 158 && v.w == 3048 && v.h == 1714);
        assert(abs((int)(v.w * 1080) - (int)(v.h * 1920)) <= 1920);
        if (swap) assert(a740_rot_needs_sw_transform(rot, sw, sh, 3048, 2032) == rot);
        /* Place a software cursor hotspot at the quarter-width / half-height
         * boundary in pre-rotated space and verify it against actual pixels. */
        uint32_t *src = calloc((size_t)sw * sh, 4);
        uint32_t *dst = malloc(3048 * 2032 * 4);
        assert(src && dst);
        memset(dst, 0xaa, 3048 * 2032 * 4);
        uint32_t sx = swap ? 540 : 480, sy = swap ? 480 : 540;
        if (rot == 2 || rot == 3) sx = sw - 1 - sx;
        if (rot == 3 || rot == 4) sy = sh - 1 - sy;
        src[sy * sw + sx] = 0xffabcdef;
        assert(a740_rot_blit_32x32(rot, (const uint8_t *)src, sw, sh, sw * 4,
            (uint8_t *)dst, NULL, 3048, 2032, 3048 * 4, 1, 0, 0, NULL, NULL, NULL, g_tile));
        assert(dst[1015 * 3048 + 762] == 0xffabcdef);
        assert(dst[1014 * 3048 + 762] == 0 && dst[1015 * 3048 + 761] == 0);
        for (uint32_t x = 0; x < 3048; ++x)
            assert(!dst[157 * 3048 + x] && !dst[1872 * 3048 + x]);
        free(src);
        free(dst);
    }
    A740_VIEWPORT v = a740_viewport(1920, 1080, 2032, 3048, A740_ROT_90);
    assert(v.x == 158 && v.y == 0 && v.w == 1714 && v.h == 3048);
    v = a740_viewport(1024, 768, 3048, 2032, A740_ROT_IDENTITY);
    assert(v.x == 168 && v.w == 2710 && v.h == 2032);
    /* Stretch-to-fill eliminates both top/bottom (16:9) and left/right (4:3) bars */
    v = a740_viewport_ex(1920, 1080, 3048, 2032, A740_ROT_IDENTITY, 1u);
    assert(v.x == 0 && v.y == 0 && v.w == 3048 && v.h == 2032);
    v = a740_viewport_ex(1440, 1080, 3048, 2032, A740_ROT_IDENTITY, 1u);
    assert(v.x == 0 && v.y == 0 && v.w == 3048 && v.h == 2032);
    v = a740_viewport_ex(1920, 1080, 3048, 2032, A740_ROT_IDENTITY, 0u);
    assert(v.x == 0 && v.y == 158 && v.w == 3048 && v.h == 1714);
}

int main(void)
{
    test_enum_and_cofunc();
    test_scaled_pointer();
    /* Odd non-multiple-of-32 dimensions */
    test_rot_exact(73u, 45u, A740_ROT_90);
    test_rot_exact(73u, 45u, A740_ROT_180);
    test_rot_exact(73u, 45u, A740_ROT_270);
    /* Full Xiaomi Pad 6S Pro resolution (3048x2032) */
    test_rot_exact(3048u, 2032u, A740_ROT_90);
    test_rot_exact(3048u, 2032u, A740_ROT_180);
    test_rot_exact(3048u, 2032u, A740_ROT_270);
    test_rgba_and_lut();
    printf("PASS: test_disp_rotate_host (all orientations, 3048x2032, dirty-tile, RGBA+LUT)\n");
    return 0;
}
