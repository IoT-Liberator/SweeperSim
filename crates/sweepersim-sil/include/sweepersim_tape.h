/* SPDX-License-Identifier: Apache-2.0 */
/* Reader of input recordings, format version 1 (docs/firmware-interface.md).
   Header only, C99. Include sil.h first if you want the struct types: a block
   is the bytes of the struct itself, on a little-endian host. */
#ifndef SWEEPERSIM_TAPE_H
#define SWEEPERSIM_TAPE_H
#include <stdint.h>
#include <stdio.h>
#include <stdlib.h>
#include <string.h>

enum { SWEEPERSIM_TAPE_CONFIG=1, SWEEPERSIM_TAPE_STORAGE=2,
       SWEEPERSIM_TAPE_INPUT=3, SWEEPERSIM_TAPE_OUTPUT=4 };

typedef struct {
    FILE *file;
    char *header;           /* "key=value\n" lines, zero terminated */
    uint64_t step;
    uint8_t *previous[10];  /* by kind and slot */
    size_t length[10];
    int ended, truncated;   /* set by the end record */
} SweeperSimTape;

typedef struct {
    uint64_t step;          /* step N began at N ms */
    uint8_t slot, kind;     /* slot 0 ap, 1 mcu */
    size_t length;
    const uint8_t *bytes;   /* valid until the next block of this kind and slot */
} SweeperSimBlock;

static int sweepersim_tape_varint(FILE *f, uint64_t *value) {
    *value = 0;
    for (int shift = 0; shift < 64; shift += 7) {
        int c = fgetc(f);
        if (c == EOF) return -1;
        *value |= (uint64_t)(c & 0x7f) << shift;
        if (c < 0x80) return 0;
    }
    return -1;
}

static void sweepersim_tape_close(SweeperSimTape *t) {
    if (t->file) fclose(t->file);
    free(t->header);
    for (int i = 0; i < 10; i++) free(t->previous[i]);
    memset(t, 0, sizeof *t);
}

/* 0 on success. */
static int sweepersim_tape_open(SweeperSimTape *t, const char *path) {
    uint8_t start[16];
    memset(t, 0, sizeof *t);
    t->file = fopen(path, "rb");
    if (!t->file) return -1;
    if (fread(start, 1, 16, t->file) != 16 || memcmp(start, "RSIMTAPE", 8) != 0
        || start[8] != 1 || start[9] || start[10] || start[11] || start[14] || start[15]) goto fail;
    {
        size_t n = start[12] | (size_t)start[13] << 8;
        t->header = (char *)calloc(n + 1, 1);
        if (!t->header || fread(t->header, 1, n, t->file) != n) goto fail;
    }
    return 0;
fail:
    sweepersim_tape_close(t);
    return -1;
}

/* 1: a block; 0: the end; -1: damaged. */
static int sweepersim_tape_next(SweeperSimTape *t, SweeperSimBlock *block) {
    for (;;) {
        uint64_t value, length, encoded;
        int tag = fgetc(t->file);
        if (tag == EOF) return 0;
        if (tag == 0) {
            int cut;
            if (sweepersim_tape_varint(t->file, &value) || (cut = fgetc(t->file)) == EOF) return -1;
            t->ended = 1;
            t->truncated = cut != 0;
            return 0;
        }
        if (tag == 1) {
            if (sweepersim_tape_varint(t->file, &t->step)) return -1;
            continue;
        }
        if (tag != 2) return -1;
        int slot = fgetc(t->file), kind = fgetc(t->file);
        if (slot < 0 || slot > 1 || kind < 0 || kind > 4
            || sweepersim_tape_varint(t->file, &length) || sweepersim_tape_varint(t->file, &encoded)
            || length > 65536) return -1;
        int key = kind * 2 + slot;
        if (length != t->length[key]) {
            uint8_t *grown = (uint8_t *)realloc(t->previous[key], length ? (size_t)length : 1);
            if (!grown) return -1;
            if (length > t->length[key]) memset(grown + t->length[key], 0, (size_t)length - t->length[key]);
            t->previous[key] = grown;
            t->length[key] = (size_t)length;
        }
        for (uint64_t at = 0; at < length;) {
            uint64_t zeros, count;
            if (sweepersim_tape_varint(t->file, &zeros) || sweepersim_tape_varint(t->file, &count)
                || zeros > length - at || count > length - at - zeros) return -1;
            at += zeros;
            while (count--) {
                int c = fgetc(t->file);
                if (c == EOF) return -1;
                t->previous[key][at++] ^= (uint8_t)c;
            }
        }
        block->step = t->step;
        block->slot = (uint8_t)slot;
        block->kind = (uint8_t)kind;
        block->length = (size_t)length;
        block->bytes = t->previous[key];
        return 1;
    }
}
#endif
