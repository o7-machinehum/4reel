#ifndef FOURREEL_DETECTION_H
#define FOURREEL_DETECTION_H

#include <stddef.h>
#include <stdint.h>

enum { DETECTION_WIDTH = 320, DETECTION_HEIGHT = 200 };

/* One outstanding frame keeps the displayed image and boxes in sync. */
uint8_t *detection_next_frame(int64_t now_ms);
void detection_submit(int64_t now_ms);
void detection_stop(void);
int detection_failed(void);
const uint8_t *detection_preview(size_t *length);

#endif
