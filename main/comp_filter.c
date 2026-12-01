/*
 * comp_filter.c
 */
#include "comp_filter.h"

void comp_filter_init(comp_filter_t *f, float tau, float ts)
{
    f->a = tau / (tau + ts);
    f->ts = ts;
    f->phi_hat = 0.0f;
    f->initialized = false;
}

float comp_filter_update(comp_filter_t *f, float phi_acc, float omega)
{
    if (!f->initialized) {
        f->phi_hat = phi_acc;
        f->initialized = true;
    } else {
        f->phi_hat = f->a * (f->phi_hat + f->ts * omega) + (1.0f - f->a) * phi_acc;
    }
    return f->phi_hat;
}
