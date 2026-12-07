// SPDX-License-Identifier: MIT
#include "rknn_api.h"

#include <dlfcn.h>
#include <math.h>
#include <errno.h>
#include <sys/socket.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <unistd.h>

enum { FRAME_W = 320, FRAME_H = 200, CLASSES = 80, ANCHOR_FIELDS = 85,
       OUTPUTS = 3, CANDIDATES = 256, MAX_DETECTIONS = 16 };

static const int anchors[OUTPUTS][3][2] = {
    {{10, 13}, {16, 30}, {33, 23}},
    {{30, 61}, {62, 45}, {59, 119}},
    {{116, 90}, {156, 198}, {373, 326}},
};

struct Runtime {
    __typeof__(rknn_init) *init;
    __typeof__(rknn_destroy) *destroy;
    __typeof__(rknn_query) *query;
    __typeof__(rknn_create_mem) *create_mem;
    __typeof__(rknn_destroy_mem) *destroy_mem;
    __typeof__(rknn_set_io_mem) *set_io_mem;
    __typeof__(rknn_run) *run;
};

struct Model {
    struct Runtime api;
    rknn_context ctx;
    bool initialized;
    rknn_tensor_attr input;
    rknn_tensor_attr outputs[OUTPUTS];
    rknn_tensor_mem *input_mem;
    rknn_tensor_mem *output_mem[OUTPUTS];
};

struct Box {
    float left, top, right, bottom, score;
    int class_id;
};

static bool bind_tensor(struct Model *model, rknn_tensor_attr *attr, rknn_tensor_mem **mem)
{
    if (attr->size_with_stride == 0 || attr->size_with_stride > 2 * 1024 * 1024)
        return false;
    *mem = model->api.create_mem(model->ctx, attr->size_with_stride);
    return *mem && model->api.set_io_mem(model->ctx, *mem, attr) == RKNN_SUCC;
}

static bool load_model(struct Model *model)
{
    void *lib = dlopen("/usr/lib/4reel-yolo/librknnmrt.so", RTLD_NOW);
    if (!lib) {
        fprintf(stderr, "RKNN runtime: %s\n", dlerror());
        return false;
    }
#define LOAD(symbol) do { \
    model->api.symbol = (__typeof__(model->api.symbol))dlsym(lib, "rknn_" #symbol); \
    if (!model->api.symbol) return false; \
} while (0)
    LOAD(init);
    LOAD(destroy);
    LOAD(query);
    LOAD(create_mem);
    LOAD(destroy_mem);
    LOAD(set_io_mem);
    LOAD(run);
#undef LOAD

    int result = model->api.init(&model->ctx, "/usr/share/4reel-yolo/yolov5n-320.rknn", 0,
                                 RKNN_FLAG_DISABLE_PROC_HIGH_PRIORITY, NULL);
    if (result != RKNN_SUCC) {
        fprintf(stderr, "RKNN model initialization failed (%d)\n", result);
        return false;
    }
    model->initialized = true;
    rknn_input_output_num io;
    rknn_tensor_attr *input = &model->input;
    if (model->api.query(model->ctx, RKNN_QUERY_IN_OUT_NUM, &io, sizeof(io)) != RKNN_SUCC ||
        io.n_input != 1 || io.n_output != OUTPUTS)
        return false;
    if (model->api.query(model->ctx, RKNN_QUERY_NATIVE_INPUT_ATTR, input, sizeof(*input)) != RKNN_SUCC ||
        input->n_dims != 4 || input->fmt != RKNN_TENSOR_NHWC ||
        input->dims[0] != 1 || input->dims[1] != FRAME_W || input->dims[2] != FRAME_W || input->dims[3] != 3) {
        fprintf(stderr, "RKNN input dimensions %u,%u,%u,%u, format %d\n",
                input->dims[0], input->dims[1], input->dims[2], input->dims[3], input->fmt);
        return false;
    }

    input->type = RKNN_TENSOR_UINT8;
    uint32_t pitch = input->w_stride ? input->w_stride : input->dims[2];
    if (pitch < input->dims[2] || 3ULL * pitch * input->dims[1] > input->size_with_stride ||
        !bind_tensor(model, input, &model->input_mem))
        return false;

    for (uint32_t i = 0; i < OUTPUTS; ++i) {
        rknn_tensor_attr *output = &model->outputs[i];
        uint32_t grid = input->dims[1] / (8U << i);
        output->index = i;
        if (model->api.query(model->ctx, RKNN_QUERY_NATIVE_NHWC_OUTPUT_ATTR, output, sizeof(*output)) != RKNN_SUCC ||
            output->n_dims != 4 || output->fmt != RKNN_TENSOR_NHWC || output->dims[0] != 1 ||
            output->dims[1] != grid || output->dims[2] != grid || output->dims[3] != 3 * ANCHOR_FIELDS ||
            output->type != RKNN_TENSOR_INT8 || output->qnt_type != RKNN_TENSOR_QNT_AFFINE_ASYMMETRIC ||
            (uint64_t)grid * grid * 3 * ANCHOR_FIELDS > output->size_with_stride ||
            !bind_tensor(model, output, &model->output_mem[i])) {
            fprintf(stderr, "RKNN output %u dimensions %u,%u,%u,%u, type %d, buffer %u\n", i,
                    output->dims[0], output->dims[1], output->dims[2], output->dims[3],
                    output->type, output->size_with_stride);
            return false;
        }
    }
    return true;
}

static void prepare_input(const struct Model *model, const uint8_t *frame)
{
    // Letterbox the grayscale frame and replicate it across RGB.
    const unsigned int width = FRAME_W;
    const unsigned int pitch = model->input.w_stride ? model->input.w_stride : width;
    const unsigned int height = FRAME_H;
    const unsigned int padding = (width - height) / 2;
    uint8_t *pixels = model->input_mem->virt_addr;
    memset(pixels, 114, model->input.size_with_stride);
    for (unsigned int y = 0; y < height; ++y) {
        uint8_t *row = pixels + (y + padding) * pitch * 3;
        for (unsigned int x = 0; x < width; ++x) {
            uint8_t value = frame[y * FRAME_W + x];
            row[3 * x] = value;
            row[3 * x + 1] = value;
            row[3 * x + 2] = value;
        }
    }
}

static float clamp(float value)
{
    return fmaxf(0, fminf(1, value));
}

static size_t decode(const struct Model *model, struct Box *boxes)
{
    const unsigned int width = FRAME_W;
    const unsigned int height = FRAME_H;
    const unsigned int padding = (width - height) / 2;
    size_t length = 0;
    size_t weakest = 0;
    for (int head = 0; head < OUTPUTS; ++head) {
        const rknn_tensor_attr *attr = &model->outputs[head];
        const int8_t *output = model->output_mem[head]->virt_addr;
        const int grid = attr->dims[1];
        const float stride = 8U << head;
        for (int y = 0; y < grid; ++y) {
            for (int x = 0; x < grid; ++x) {
                for (int a = 0; a < 3; ++a) {
                    const int8_t *cell = output + ((y * grid + x) * 3 + a) * ANCHOR_FIELDS;
                    float objectness = (cell[4] - attr->zp) * attr->scale;
                    if (objectness < 0.25f)
                        continue;
                    int label = 0;
                    for (int k = 1; k < CLASSES; ++k)
                        if (cell[5 + k] > cell[5 + label])
                            label = k;
                    float score = clamp(objectness * (cell[5 + label] - attr->zp) * attr->scale);
                    if (score < 0.25f || (length == CANDIDATES && score <= boxes[weakest].score))
                        continue;
                    float fx = 2 * (cell[0] - attr->zp) * attr->scale;
                    float fy = 2 * (cell[1] - attr->zp) * attr->scale;
                    float fw = 2 * (cell[2] - attr->zp) * attr->scale;
                    float fh = 2 * (cell[3] - attr->zp) * attr->scale;
                    float cx = (fx - 0.5f + x) * stride;
                    float cy = (fy - 0.5f + y) * stride - padding;
                    float hw = fw * fw * anchors[head][a][0] / 2;
                    float hh = fh * fh * anchors[head][a][1] / 2;
                    struct Box candidate = {clamp((cx - hw) / width), clamp((cy - hh) / height),
                                            clamp((cx + hw) / width), clamp((cy + hh) / height),
                                            score, label};
                    if (candidate.right <= candidate.left || candidate.bottom <= candidate.top)
                        continue;
                    boxes[length < CANDIDATES ? length++ : weakest] = candidate;
                    if (length == CANDIDATES) {
                        weakest = 0;
                        for (size_t i = 1; i < length; ++i)
                            if (boxes[i].score < boxes[weakest].score)
                                weakest = i;
                    }
                }
            }
        }
    }
    return length;
}

static int score_order(const void *first, const void *second)
{
    float a = ((const struct Box *)first)->score;
    float b = ((const struct Box *)second)->score;
    return (a < b) - (a > b);
}

static float overlap(const struct Box *a, const struct Box *b)
{
    float w = fmaxf(0, fminf(a->right, b->right) - fmaxf(a->left, b->left));
    float h = fmaxf(0, fminf(a->bottom, b->bottom) - fmaxf(a->top, b->top));
    float area_a = (a->right - a->left) * (a->bottom - a->top);
    float area_b = (b->right - b->left) * (b->bottom - b->top);
    return w * h / (area_a + area_b - w * h);
}

static size_t encode_detections(char *json, size_t capacity, struct Box *boxes, size_t length)
{
    qsort(boxes, length, sizeof(*boxes), score_order);
    json[0] = '[';
    size_t used = 1;
    unsigned int emitted = 0;
    for (size_t i = 0; i < length && emitted < MAX_DETECTIONS; ++i) {
        const struct Box *box = &boxes[i];
        if (box->score == 0)
            continue;
        int left = lroundf(box->left * 1000);
        int top = lroundf(box->top * 1000);
        int right = lroundf(box->right * 1000);
        int bottom = lroundf(box->bottom * 1000);
        if (left >= right || top >= bottom)
            continue;
        int written = snprintf(json + used, capacity - used, "%s{\"class_id\":%d,\"confidence\":%d,\"bounds\":[%d,%d,%d,%d]}",
                emitted ? "," : "", box->class_id, (int)lroundf(box->score * 1000),
                left, top, right, bottom);
        if (written < 0 || (size_t)written >= capacity - used)
            return 0;
        used += written;
        ++emitted;
        for (size_t j = i + 1; j < length; ++j)
            if (box->class_id == boxes[j].class_id && overlap(box, &boxes[j]) > 0.45f)
                boxes[j].score = 0;
    }
    json[used++] = ']';
    return used;
}

static void close_model(struct Model *model)
{
    if (!model->initialized)
        return;
    for (unsigned int i = 0; i < OUTPUTS; ++i)
        if (model->output_mem[i])
            model->api.destroy_mem(model->ctx, model->output_mem[i]);
    if (model->input_mem)
        model->api.destroy_mem(model->ctx, model->input_mem);
    model->api.destroy(model->ctx);
}

int main(int argc, char **argv)
{
    (void)argv;
    if (argc != 1)
        return 2;
    struct Model model = {0};
    if (!load_model(&model)) {
        fprintf(stderr, "Could not load YOLOv5 Nano.\n");
        close_model(&model);
        return 1;
    }

    uint8_t frame[FRAME_W * FRAME_H];
    struct Box boxes[CANDIDATES];
    char json[2048];
    int status = 0;
    for (;;) {
        ssize_t count = recv(STDIN_FILENO, frame, sizeof(frame), MSG_TRUNC);
        if (count < 0 && errno == EINTR)
            continue;
        if (count == 0)
            break;
        if (count != sizeof(frame)) {
            status = 1;
            break;
        }
        prepare_input(&model, frame);
        int result = model.api.run(model.ctx, NULL);
        if (result != RKNN_SUCC) {
            fprintf(stderr, "RKNN inference failed (%d)\n", result);
            status = 1;
            break;
        }
        size_t length = encode_detections(json, sizeof(json), boxes, decode(&model, boxes));
        if (!length || send(STDIN_FILENO, json, length, MSG_NOSIGNAL) != (ssize_t)length) {
            status = 1;
            break;
        }
    }
    close_model(&model);
    return status;
}
