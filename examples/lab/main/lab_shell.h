/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Adapted from NoModem on 2026-12-19 for the SPP console. */
#ifndef LAB_SHELL_H_
#define LAB_SHELL_H_

#include <stdbool.h>

struct lab_shell {
	const char *stamp;
	bool (*run)(char **w, int n);
};

void lab_shell_run(const struct lab_shell *app) __attribute__((noreturn));

#endif /* LAB_SHELL_H_ */
