/*
 * balance_test.h - rough test of PD angle + PI velocity/position (see balance_test.c)
 */
#pragma once

/* Called from app_main. Creates the ctrl, log, print and key tasks, then returns. */
void balance_test_run(void);
