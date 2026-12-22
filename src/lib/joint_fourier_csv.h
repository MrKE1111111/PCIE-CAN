#ifndef JOINT_FOURIER_CSV_H
#define JOINT_FOURIER_CSV_H

#include <stddef.h>

/* File-size/CPU bound only; joint count is always supplied by the group. */
#define JOINT_FOURIER_MAX_HARMONICS 32u

typedef struct {
    size_t count;
    size_t harmonics;
    double *offset;
    double *sine;
    double *cosine;
    unsigned char *configured;
} joint_fourier_profile;

/* Strict header: index,offset_rad,a1_rad,b1_rad,...,aK_rad,bK_rad.
 * Decimal motor indices map to caller-supplied indices, in any row order.
 * Missing rows hold their freshly captured initial positions (caller fills
 * offset); unknown/duplicate rows, nonfinite values and malformed files fail.
 * out must be empty on success; failure leaves it unchanged. No hardware IO. */
int joint_fourier_profile_load(const char *path, size_t count, const unsigned int *indices,
                               joint_fourier_profile *out, char *error, size_t error_size);
void joint_fourier_profile_free(joint_fourier_profile *profile);

#endif
