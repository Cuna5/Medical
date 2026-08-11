#ifndef BOARD_AUTO_TEST_H
#define BOARD_AUTO_TEST_H

#include "app_types.h"

/*
 * Dedicated one-shot motor PWM diagnostic. The normal acquisition application
 * is not started while this is 1. Set it back to 0 after the bench test.
 */
#define BOARD_AUTO_TEST_MODE 0U

/* Skip sensor tests and run only CUN, GUAN and CHI motor pulse tests. */
#define BOARD_AUTO_TEST_MOTORS_ONLY 1U

/* Creates the one-shot board diagnostic task. */
app_status_t board_auto_test_start(void);

#endif
