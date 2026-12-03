#include "depth.h"

#include <limits.h>
#include <math.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

#define PIXELS (DEPTH_W * DEPTH_H)
#define SEARCH_NEAR_MM 75.0
#define SEARCH_FAR_MM 5000.0
#define SEARCH_MARGIN_PX 2
#define ALIGNMENT_LIMIT 12
#define NORMALIZE_RADIUS 4

static uint8_t filtered[2][PIXELS], smooth[PIXELS];

static double magnitude(double value)
{
	return value < 0 ? -value : value;
}

static inline void consider_match(int disparity, int cost, int *best,
				  int *second, int *best_disparity)
{
	if (cost < *best) {
		*second = *best;
		*best = cost;
		*best_disparity = disparity;
	} else if (cost < *second) {
		*second = cost;
	}
}

static int invalid(char *error, size_t size, const char *message)
{
	if (error && size)
		snprintf(error, size, "%s", message);
	return -1;
}

static int point_valid(const struct CalPoint *p)
{
	return p && isfinite(p->lx) && isfinite(p->ly) &&
		isfinite(p->rx) && isfinite(p->ry) &&
		isfinite(p->distance_mm) && p->distance_mm > 0 &&
		p->lx >= 0 && p->lx < DEPTH_W &&
		p->rx >= 0 && p->rx < DEPTH_W &&
		p->ly >= 0 && p->ly < DEPTH_H &&
		p->ry >= 0 && p->ry < DEPTH_H;
}

int calibration_solve(const struct CalPoint *near, const struct CalPoint *far,
		      struct Calibration *out, char *error, size_t error_size)
{
	double near_d, far_d, scale, offset, vertical;

	if (out)
		out->valid = 0;
	if (!out || !point_valid(near) || !point_valid(far))
		return invalid(error, error_size, "Both points must be inside the stereo images and have positive finite distances.");
	if (near->distance_mm >= far->distance_mm)
		return invalid(error, error_size, "Near distance must be smaller than far distance.");

	near_d = near->lx - near->rx;
	far_d = far->lx - far->rx;
	if (magnitude(near_d - far_d) <= 1.0)
		return invalid(error, error_size, "Near and far disparities must differ by more than one pixel; select matching features at distinct distances.");
	vertical = ((near->ry - near->ly) + (far->ry - far->ly)) * 0.5;
	if (magnitude(vertical) > ALIGNMENT_LIMIT ||
	    magnitude((near->ry - near->ly) - (far->ry - far->ly)) > 4.0)
		return invalid(error, error_size, "Vertical offsets disagree or exceed 12 pixels; align the stereo images first.");

	scale = (near_d - far_d) /
		(1.0 / near->distance_mm - 1.0 / far->distance_mm);
	offset = near_d - scale / near->distance_mm;
	if (!isfinite(scale) || !isfinite(offset) || scale == 0 ||
	    offset < -MAX_DISPARITY || offset > MAX_DISPARITY ||
	    near_d < -MAX_DISPARITY || near_d > MAX_DISPARITY ||
	    far_d < -MAX_DISPARITY || far_d > MAX_DISPARITY)
		return invalid(error, error_size, "Calibration implies an unsupported disparity range (maximum 96 pixels).");

	out->offset_px = offset;
	out->scale_px_mm = scale;
	out->vertical_px = vertical;
	out->valid = 1;
	if (error && error_size)
		error[0] = '\0';
	return 0;
}

static void prepare_image(const uint8_t *image, uint8_t *output)
{
	/* The Bayer-preserving downsamplers produce alternating sample phases.
	 * Smooth the phase pattern before removing local brightness offsets. */
	for (int y = 0; y < DEPTH_H; ++y) {
		const uint8_t *above = image + (y > 0 ? y - 1 : y) * DEPTH_W;
		const uint8_t *row = image + y * DEPTH_W;
		const uint8_t *below = image + (y + 1 < DEPTH_H ? y + 1 : y) * DEPTH_W;
		for (int x = 0; x < DEPTH_W; ++x) {
			int l = x > 0 ? x - 1 : x;
			int r = x + 1 < DEPTH_W ? x + 1 : x;
			int sum = above[l] + 2 * above[x] + above[r] +
				 2 * (row[l] + 2 * row[x] + row[r]) +
				 below[l] + 2 * below[x] + below[r];
			smooth[y * DEPTH_W + x] = (sum + 8) / 16;
		}
	}

	/* Rolling column sums keep the 9x9 local mean small and inexpensive. */
	unsigned columns[DEPTH_W] = {0};
	for (int y = 0; y <= NORMALIZE_RADIUS; ++y)
		for (int x = 0; x < DEPTH_W; ++x)
			columns[x] += smooth[y * DEPTH_W + x];
	for (int y = 0; y < DEPTH_H; ++y) {
		int top = y > NORMALIZE_RADIUS ? y - NORMALIZE_RADIUS : 0;
		int bottom = y + NORMALIZE_RADIUS < DEPTH_H ? y + NORMALIZE_RADIUS : DEPTH_H - 1;
		unsigned sum = 0;
		for (int x = 0; x < NORMALIZE_RADIUS; ++x)
			sum += columns[x];
		for (int x = 0; x < DEPTH_W; ++x) {
			int left = x > NORMALIZE_RADIUS ? x - NORMALIZE_RADIUS : 0;
			int right = x + NORMALIZE_RADIUS < DEPTH_W ? x + NORMALIZE_RADIUS : DEPTH_W - 1;
			if (x + NORMALIZE_RADIUS < DEPTH_W)
				sum += columns[right];
			if (x > NORMALIZE_RADIUS)
				sum -= columns[left - 1];
			unsigned area = (right - left + 1) * (bottom - top + 1);
			int mean = (sum + area / 2) / area;
			int value = 128 + 3 * (smooth[y * DEPTH_W + x] - mean);
			output[y * DEPTH_W + x] = value < 0 ? 0 : value > 255 ? 255 : value;
		}
		for (int x = 0; x < DEPTH_W; ++x) {
			if (y >= NORMALIZE_RADIUS)
				columns[x] -= smooth[top * DEPTH_W + x];
			if (bottom + 1 < DEPTH_H)
				columns[x] += smooth[(bottom + 1) * DEPTH_W + x];
		}
	}
}

static void update_alignment(const uint8_t *left, const uint8_t *right,
			     struct StereoAlignment *alignment)
{
	enum { PATCH_STEP = 2, TILE = 8, REVERSE_SEARCH = 8, MAX_PATCH_COST = 540 };
	int score[2 * ALIGNMENT_LIMIT + 1] = {0};
	int samples = 0;

	/* Camera geometry stays fixed for the capture session. */
	if (alignment->valid)
		return;
	if (alignment->frames_until_check) {
		--alignment->frames_until_check;
		return;
	}
	alignment->frames_until_check = 15;
	/* Score each vertical shift by the best horizontal patch match at
	 * corners spread across the overlap. Clip outliers from occlusions. */
	for (int row = ALIGNMENT_LIMIT + 4; row + TILE + ALIGNMENT_LIMIT + PATCH_STEP <= DEPTH_H; row += 10) {
		for (int col = 42; col + TILE + REVERSE_SEARCH + PATCH_STEP <= DEPTH_W; col += 11) {
			int x = col, y = row, strongest = 11;
			for (int iy = row; iy < row + TILE; ++iy)
				for (int ix = col; ix < col + TILE; ++ix) {
					const uint8_t *p = &left[iy * DEPTH_W + ix];
					int gx = abs(p[PATCH_STEP] - p[-PATCH_STEP]);
					int gy = abs(p[PATCH_STEP * DEPTH_W] - p[-PATCH_STEP * DEPTH_W]);
					int strength = gx < gy ? gx : gy;
					if (strength > strongest) {
						strongest = strength;
						x = ix;
						y = iy;
					}
				}
			if (strongest < 12)
				continue;
			++samples;
			for (int dy = -ALIGNMENT_LIMIT; dy <= ALIGNMENT_LIMIT; ++dy) {
				int best = MAX_PATCH_COST;
				int last = x - PATCH_STEP < MAX_DISPARITY ? x - PATCH_STEP : MAX_DISPARITY;
				for (int d = -REVERSE_SEARCH; d <= last; ++d) {
					int cost = 0;
					for (int py = -PATCH_STEP; py <= PATCH_STEP; py += PATCH_STEP) {
						const uint8_t *a = left + (y + py) * DEPTH_W + x;
						const uint8_t *b = right + (y + py + dy) * DEPTH_W + x - d;
						cost += abs(a[-PATCH_STEP] - b[-PATCH_STEP]) +
							abs(a[0] - b[0]) + abs(a[PATCH_STEP] - b[PATCH_STEP]);
					}
					if (cost < best)
						best = cost;
				}
				score[dy + ALIGNMENT_LIMIT] += best;
			}
		}
	}
	int best = INT_MAX, second = INT_MAX, offset = 0;
	for (int dy = -ALIGNMENT_LIMIT; dy <= ALIGNMENT_LIMIT; ++dy)
		consider_match(dy, score[dy + ALIGNMENT_LIMIT], &best, &second, &offset);
	if (samples >= 8 && best < MAX_PATCH_COST * samples * 2 / 3 &&
	    second - best >= 10 * samples &&
	    best * 10 < second * 9) {
		alignment->vertical_px = offset;
		alignment->valid = 1;
	}
}

void depth_compute(const uint8_t *left, const uint8_t *right,
		   const struct Calibration *cal, struct StereoAlignment *alignment,
		   uint8_t *visual,
		   uint16_t *depth_mm)
{
	int min_d = 0, max_d = MAX_DISPARITY, vertical = 0;
	int calibrated = cal && cal->valid;

	if (!left || !right || !visual || !depth_mm)
		return;
	memset(visual, 0, PIXELS);
	memset(depth_mm, 0, PIXELS * sizeof(*depth_mm));
	prepare_image(left, filtered[0]);
	prepare_image(right, filtered[1]);
	left = filtered[0];
	right = filtered[1];
	if (!calibrated && alignment) {
		update_alignment(left, right, alignment);
		vertical = alignment->vertical_px;
	}
	if (calibrated) {
		double lower;
		double upper;

		vertical = (int)(cal->vertical_px +
				 (cal->vertical_px >= 0 ? 0.5 : -0.5));
		/* Camera order determines the sign of scale, not physical distance. */
		double near_d = cal->offset_px + cal->scale_px_mm / SEARCH_NEAR_MM;
		double far_d = cal->offset_px + cal->scale_px_mm / SEARCH_FAR_MM;
		lower = floor(fmin(near_d, far_d)) - SEARCH_MARGIN_PX;
		upper = ceil(fmax(near_d, far_d)) + SEARCH_MARGIN_PX;
		if (!isfinite(lower) || !isfinite(upper))
			return;
		if (lower < -MAX_DISPARITY)
			min_d = -MAX_DISPARITY;
		else if (lower > MAX_DISPARITY)
			min_d = MAX_DISPARITY;
		else
			min_d = (int)lower;
		if (upper > MAX_DISPARITY)
			max_d = MAX_DISPARITY;
		else if (upper < -MAX_DISPARITY)
			max_d = -MAX_DISPARITY;
		else
			max_d = (int)upper;
		if (min_d > max_d)
			return;
	}

	stereo_sad_compute(left, right, min_d, max_d, vertical, cal, visual, depth_mm);
}

int depth_self_test(void)
{
	static uint8_t left[PIXELS], right[PIXELS], visual[PIXELS];
	static uint16_t depth_mm[PIXELS];
	const struct CalPoint near = { 80, 50, 70, 50, 500 };
	const struct CalPoint far = { 80, 50, 75, 50, 1000 };
	struct Calibration cal = { 0 };
	uint32_t state = 0x12345678;
	int valid = 0;
	int x, y;

	if (calibration_solve(&near, &far, &cal, NULL, 0) ||
	    magnitude(cal.offset_px) > 0.01 ||
	    magnitude(cal.scale_px_mm - 5000.0) > 0.01)
		return -1;
	for (y = 0; y < DEPTH_H; ++y)
		for (x = 0; x < DEPTH_W; ++x) {
			state ^= state << 13;
			state ^= state >> 17;
			state ^= state << 5;
			left[y * DEPTH_W + x] = (uint8_t)state;
		}
	for (y = 0; y < DEPTH_H; ++y)
		for (x = 0; x < DEPTH_W; ++x)
			right[y * DEPTH_W + x] =
				x + 10 < DEPTH_W ? left[y * DEPTH_W + x + 10] : 0;
	depth_compute(left, right, &cal, NULL, visual, depth_mm);
	for (y = 0; y < DEPTH_H; ++y)
		for (x = 0; x < DEPTH_W; ++x)
			if (visual[y * DEPTH_W + x] &&
			    abs(depth_mm[y * DEPTH_W + x] - 500) <= 15)
				valid++;
	if (valid < PIXELS / 8)
		return -1;

	struct StereoAlignment alignment = {0};
	memset(right, 0, sizeof(right));
	for (y = 3; y < DEPTH_H; ++y)
		for (x = 0; x + 10 < DEPTH_W; ++x)
			right[y * DEPTH_W + x] = left[(y - 3) * DEPTH_W + x + 10] / 2 + 40;
	depth_compute(left, right, NULL, &alignment, visual, depth_mm);
	if (!alignment.valid || alignment.vertical_px != 3)
		return -1;

	/* An uncalibrated nearby target must still match past the old 32 px limit. */
	memset(right, 0, sizeof(right));
	for (y = 3; y < DEPTH_H; ++y)
		for (x = 0; x + 55 < DEPTH_W; ++x)
			right[y * DEPTH_W + x] = left[(y - 3) * DEPTH_W + x + 55];
	depth_compute(left, right, NULL, &alignment, visual, depth_mm);
	valid = 0;
	int expected = 1 + (int)(55 * 254.0 / MAX_DISPARITY + 0.5);
	for (int i = 0; i < PIXELS; ++i)
		if (abs(visual[i] - expected) <= 3 && depth_mm[i] == 0)
			++valid;
	if (valid < PIXELS / 8)
		return -1;

	alignment = (struct StereoAlignment){0};
	memset(left, 128, sizeof(left));
	memset(right, 128, sizeof(right));
	depth_compute(left, right, NULL, &alignment, visual, depth_mm);
	return !alignment.valid && alignment.vertical_px == 0 ? 0 : -1;
}
