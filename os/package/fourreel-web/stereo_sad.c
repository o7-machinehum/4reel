#define _POSIX_C_SOURCE 200809L
#include "depth.h"

#include <math.h>
#include <stdlib.h>
#include <string.h>
#include <time.h>

#ifdef __ARM_FEATURE_SIMD32
#include <arm_acle.h>
#endif

#define BLOCK 4
#define COLS (DEPTH_W / BLOCK)
#define ROWS (DEPTH_H / BLOCK)
#define COUNT (COLS * ROWS)
#define MAX_LABELS (2 * MAX_DISPARITY + 1)
#define INVALID_COST 4095

_Static_assert(DEPTH_W % BLOCK == 0 && DEPTH_H % BLOCK == 0, "SAD block alignment");

static uint16_t raw_cost[COUNT * MAX_LABELS];
static uint16_t path_cost[COUNT * MAX_LABELS];
static double search_ms;
static unsigned disparities;

double stereo_sad_milliseconds(void) { return search_ms; }
unsigned stereo_sad_disparities(void) { return disparities; }

static double now_ms(void)
{
    struct timespec now;
    clock_gettime(CLOCK_MONOTONIC, &now);
    return now.tv_sec * 1000.0 + now.tv_nsec / 1000000.0;
}

static void block_costs(const uint8_t *left, const uint8_t *right,
                        int first, int last, int min_d, uint16_t *cost)
{
#ifdef __ARM_FEATURE_SIMD32
    /* One packed SAD instruction per row. memcpy permits unaligned right
     * pixels and lets ARMv7 load the four bytes as a single word. */
    uint32_t a[BLOCK];
    for (int y = 0; y < BLOCK; ++y)
        memcpy(&a[y], left + y * DEPTH_W, BLOCK);
#endif
    for (int d = first; d <= last; ++d) {
        unsigned sum = 0;
        for (int y = 0; y < BLOCK; ++y) {
            const uint8_t *b = right + y * DEPTH_W - d;
#ifdef __ARM_FEATURE_SIMD32
            uint32_t row;
            memcpy(&row, b, BLOCK);
            sum = __usada8(a[y], row, sum);
#else
            for (int x = 0; x < BLOCK; ++x)
                sum += abs(left[y * DEPTH_W + x] - b[x]);
#endif
        }
        cost[d - min_d] = sum;
    }
}

static void aggregate_path(int block, int step, int length, int labels,
                           const uint8_t tone[COUNT])
{
    enum { SMALL_JUMP = 32, EDGE_JUMP = 64, FLAT_JUMP = 192 };
    uint16_t rows[2][MAX_LABELS + 2];
    uint16_t *previous = rows[0] + 1, *current = rows[1] + 1;
    previous[-1] = previous[labels] = UINT16_MAX;
    current[-1] = current[labels] = UINT16_MAX;
    unsigned previous_min = UINT16_MAX;
    for (int d = 0; d < labels; ++d) {
        unsigned cost = raw_cost[block * labels + d];
        path_cost[block * labels + d] += cost;
        previous[d] = cost;
        if (cost < previous_min)
            previous_min = cost;
    }

    /* Favor smooth disparity along each row and column, with a smaller
     * penalty across brightness edges where depth can change abruptly. */
    for (int i = 1; i < length; ++i) {
        block += step;
        unsigned jump = abs(tone[block] - tone[block - step]) >= 12 ? EDGE_JUMP : FLAT_JUMP;
        unsigned current_min = UINT16_MAX;
        for (int d = 0; d < labels; ++d) {
            unsigned cost = previous_min + jump;
            if (previous[d] < cost)
                cost = previous[d];
            if (previous[d - 1] + (unsigned)SMALL_JUMP < cost)
                cost = previous[d - 1] + SMALL_JUMP;
            if (previous[d + 1] + (unsigned)SMALL_JUMP < cost)
                cost = previous[d + 1] + SMALL_JUMP;
            cost = cost - previous_min + raw_cost[block * labels + d];
            path_cost[block * labels + d] += cost;
            current[d] = cost;
            if (cost < current_min)
                current_min = cost;
        }
        uint16_t *next = previous;
        previous = current;
        current = next;
        previous_min = current_min;
    }
}

void stereo_sad_compute(const uint8_t *left, const uint8_t *right,
                        int min_d, int max_d, int vertical,
                        const struct Calibration *cal,
                        uint8_t *visual, uint16_t *depth_mm)
{
    double start = now_ms();
    int labels = max_d - min_d + 1;
    uint8_t textured[COUNT], tone[COUNT];
    memset(path_cost, 0, COUNT * labels * sizeof(path_cost[0]));
    for (int y = 0; y < ROWS; ++y)
        for (int x = 0; x < COLS; ++x) {
            int i = y * COLS + x;
            uint16_t *cost = raw_cost + i * labels;
            for (int d = 0; d < labels; ++d)
                cost[d] = INVALID_COST;
            int lo = 255, hi = 0, sum = 0;
            const uint8_t *a = left + y * BLOCK * DEPTH_W + x * BLOCK;
            for (int dy = 0; dy < BLOCK; ++dy)
                for (int dx = 0; dx < BLOCK; ++dx) {
                    int value = a[dy * DEPTH_W + dx];
                    if (value < lo) lo = value;
                    if (value > hi) hi = value;
                    sum += value;
                }
            textured[i] = hi - lo >= 12;
            tone[i] = sum / (BLOCK * BLOCK);
            int right_y = y * BLOCK + vertical;
            if (right_y < 0 || right_y + BLOCK > DEPTH_H)
                continue;
            int first = x * BLOCK + BLOCK - DEPTH_W;
            int last = x * BLOCK;
            if (first < min_d) first = min_d;
            if (last > max_d) last = max_d;
            block_costs(a, right + right_y * DEPTH_W + x * BLOCK,
                        first, last, min_d, cost);
        }
    search_ms = now_ms() - start;
    disparities = labels;

    for (int y = 0; y < ROWS; ++y) {
        aggregate_path(y * COLS, 1, COLS, labels, tone);
        aggregate_path((y + 1) * COLS - 1, -1, COLS, labels, tone);
    }
    for (int x = 0; x < COLS; ++x) {
        aggregate_path(x, COLS, ROWS, labels, tone);
        aggregate_path((ROWS - 1) * COLS + x, -COLS, ROWS, labels, tone);
    }
    int calibrated = cal && cal->valid;
    double offset = calibrated ? cal->offset_px : 0;
    for (int y = 0; y < ROWS; ++y)
        for (int x = 0; x < COLS; ++x) {
            int i = y * COLS + x;
            if (!textured[i])
                continue;
            const uint16_t *raw = raw_cost + i * labels;
            const uint16_t *cost = path_cost + i * labels;
            int best = 0;
            for (int d = 1; d < labels; ++d)
                if (cost[d] < cost[best])
                    best = d;
            int alternative = UINT16_MAX;
            for (int d = 0; d < labels; ++d)
                if (abs(d - best) > 1 && raw[d] != INVALID_COST && cost[d] < alternative)
                    alternative = cost[d];
            if (raw[best] > 384 || alternative == UINT16_MAX ||
                alternative - cost[best] < 128 || alternative * 100 < cost[best] * 112)
                continue;

            /* Adjacent labels belong to the same minimum and refine it
             * to a fractional pixel when both neighbors are available. */
            double disparity = min_d + best;
            if (best > 0 && best + 1 < labels &&
                raw[best - 1] != INVALID_COST && raw[best + 1] != INVALID_COST) {
                int low = cost[best - 1], high = cost[best + 1];
                int curvature = low + high - 2 * cost[best];
                if (curvature > 0)
                    disparity += (low - high) / (2.0 * curvature);
            }
            double parallax = disparity - offset;
            if (parallax == 0 || (!calibrated && parallax < 0))
                continue;
            uint16_t mm = 0;
            if (calibrated) {
                double distance = cal->scale_px_mm / parallax;
                if (!isfinite(distance) || distance < 1 || distance > 65535)
                    continue;
                mm = (uint16_t)(distance + 0.5);
            }
            uint8_t color = 1 + (uint8_t)(fmin(fabs(parallax), MAX_DISPARITY) *
                                        254 / MAX_DISPARITY + 0.5);
            for (int dy = 0; dy < BLOCK; ++dy)
                for (int dx = 0; dx < BLOCK; ++dx) {
                    int p = (y * BLOCK + dy) * DEPTH_W + x * BLOCK + dx;
                    visual[p] = color;
                    depth_mm[p] = mm;
                }
        }
}
