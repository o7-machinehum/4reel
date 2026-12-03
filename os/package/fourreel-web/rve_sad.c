#define _POSIX_C_SOURCE 200809L
#include "rve_sad.h"
#include "rve_abi.h"
#include "depth.h"
#include <errno.h>
#include <stdio.h>
#include <string.h>
#include <unistd.h>

#define BLOCK 4
#define COLS (DEPTH_W / BLOCK)
#define ROWS (DEPTH_H / BLOCK)
#define COUNT (COLS * ROWS)
#define OUT_STRIDE ((COLS + 15) & ~15)
#define IMAGE_BYTES (DEPTH_W * DEPTH_H)
#define COST_BYTES (OUT_STRIDE * ROWS * 2)
_Static_assert(DEPTH_W % 16 == 0 && DEPTH_H % 4 == 0, "SAD dimensions");

static void *memory[3];
static RveImage input[2], output;
static int initialized, state;
static char status[96] = "RVE SAD pending first frame";

const char *rve_sad_status(void) { return status; }

void rve_sad_close(void)
{
    if (initialized)
        RK_MPI_IVE_Deinit();
    initialized = 0;
    if (state > 0) {
        state = 0;
        snprintf(status, sizeof(status), "RVE SAD pending first frame");
    }
    for (int i = 0; i < 3; ++i) {
        if (memory[i])
            RK_MPI_MMZ_Free(memory[i]);
        memory[i] = NULL;
    }
}

static int fail(const char *reason)
{
    snprintf(status, sizeof(status), "CPU fallback: %s", reason);
    fprintf(stderr, "4reel depth: %s\n", status);
    state = -1;
    rve_sad_close();
    return -1;
}

static void image_init(RveImage *image, void *block, int width, int height,
                       int stride, int type)
{
    memset(image, 0, sizeof(*image));
    image->width = width;
    image->height = height;
    image->stride[0] = stride; /* SDK strides count pixels, including U16. */
    image->type = type;
    image->physical[0] = RK_MPI_MB_Handle2PhysAddr(block);
    image->virtual_address[0] = (uintptr_t)RK_MPI_MB_Handle2VirAddr(block);
}

static int submit(void)
{
    /* MB_4X4, SAD-only, full 16-bit cost (0..4080). */
    RveSadControl control = {.mode = 0, .output_mode = 0, .output_bits = 1};
    int32_t handle = 0;
    return RK_MPI_IVE_SAD(&handle, &input[0], &input[1], &output, NULL,
                          &control, true);
}

static int sync_block(int index, int end)
{
    void *address = RK_MPI_MB_Handle2VirAddr(memory[index]);
    uint32_t size = RK_MPI_MMZ_GetSize(memory[index]);
    return end ? RK_MPI_MMZ_FlushCacheVaddrEnd(address, size, 2) :
                 RK_MPI_MMZ_FlushCacheVaddrStart(address, size, 2);
}

int rve_sad_self_test(void)
{
    if (state)
        return state > 0 ? 0 : -1;
    if (access("/dev/rve", R_OK | W_OK))
        return fail("RVE device unavailable");
    for (int i = 0; i < 3; ++i)
        if (RK_MPI_MMZ_Alloc(&memory[i], i == 2 ? COST_BYTES : IMAGE_BYTES, 1))
            return fail("CMA allocation or physical-address lookup failed");
    image_init(&input[0], memory[0], DEPTH_W, DEPTH_H, DEPTH_W, 0);
    image_init(&input[1], memory[1], DEPTH_W, DEPTH_H, DEPTH_W, 0);
    image_init(&output, memory[2], COLS, ROWS, OUT_STRIDE, 9);
    if (RK_MPI_IVE_Init())
        return fail("RVE initialization failed");
    initialized = 1;

    /* Compare every returned hardware cost against a CPU reference. Two
     * patterns verify stride, 16-bit output, cache visibility and completion. */
    for (int test = 0; test < 2; ++test) {
        for (int i = 0; i < 3; ++i)
            if (sync_block(i, 0))
                return fail("DMA synchronization failed");
        uint8_t *a = RK_MPI_MB_Handle2VirAddr(memory[0]);
        uint8_t *b = RK_MPI_MB_Handle2VirAddr(memory[1]);
        uint16_t *cost = RK_MPI_MB_Handle2VirAddr(memory[2]);
        for (int i = 0; i < IMAGE_BYTES; ++i) {
            a[i] = test ? (uint8_t)(i * 37 + i / DEPTH_W * 13) : 0;
            b[i] = test ? (uint8_t)(i * 19 + 11) : 255;
        }
        memset(cost, 0xa5, COST_BYTES);
        for (int i = 0; i < 3; ++i)
            if (sync_block(i, 1))
                return fail("DMA synchronization failed");
        if (submit())
            return fail("SAD self-test submission failed");
        if (sync_block(2, 0))
            return fail("SAD self-test synchronization failed");
        int correct = 1;
        for (int y = 0; y < ROWS; ++y)
            for (int x = 0; x < COLS; ++x) {
                unsigned reference = 0;
                for (int dy = 0; dy < BLOCK; ++dy)
                    for (int dx = 0; dx < BLOCK; ++dx) {
                        int i = (y * BLOCK + dy) * DEPTH_W + x * BLOCK + dx;
                        int av = test ? (uint8_t)(i * 37 + i / DEPTH_W * 13) : 0;
                        int bv = test ? (uint8_t)(i * 19 + 11) : 255;
                        reference += av > bv ? av - bv : bv - av;
                    }
                if (cost[y * OUT_STRIDE + x] != reference)
                    correct = 0;
            }
        if (sync_block(2, 1))
            return fail("SAD self-test synchronization failed");
        if (!correct)
            return fail("hardware SAD did not match CPU reference");
    }
    state = 1;
    snprintf(status, sizeof(status), "RVE SAD 4x4 (40x25 depth grid)");
    return 0;
}
