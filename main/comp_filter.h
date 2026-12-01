/*
 * comp_filter.h - first-order complementary filter for the angle phi
 *
 *   phi_hat = a*(phi_hat + Ts*omega) + (1-a)*phi_acc,   a = tau/(tau+Ts)
 *
 * Units: phi [rad], omega [rad/s]. Single precision.
 */
#pragma once

#include <stdbool.h>

typedef struct {
    float a;
    float ts;
    float phi_hat;
    bool initialized;
} comp_filter_t;

void comp_filter_init(comp_filter_t *f, float tau, float ts);

/* First sample: phi_hat = phi_acc. After that: the filter equation. */
float comp_filter_update(comp_filter_t *f, float phi_acc, float omega);
