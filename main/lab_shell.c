/* SPDX-License-Identifier: AGPL-3.0-or-later */
/* Adapted from NoModem on 2026-12-19 for the SPP console. */
#include <string.h>

#include "esp_system.h"

#include "lab_shell.h"
#include "sdr_os.h"

#define PROMPT "spp> "
enum { line_max = 640, words_max = 8 };

static char line[line_max];

static void put(const char *text)
{
	(void)sdr_console_write(text, strlen(text));
	(void)sdr_console_write("\n", 1);
}

static void prompt(void)
{
	(void)sdr_console_write(PROMPT, sizeof(PROMPT) - 1);
	sdr_console_sync();
}

static void run(const struct lab_shell *app, char *text)
{
	char *w[words_max], *save = NULL;
	int n = 0;

	for (char *t = strtok_r(text, " \t", &save); t && n < words_max; t = strtok_r(NULL, " \t", &save)) w[n++] = t;
	if (n == 0) return;

	if (n == 1 && !strcmp(w[0], "version")) {
		put(app->stamp);
	} else if (n == 1 && !strcmp(w[0], "reset")) {
		put("reset: restarting");
		sdr_console_sync();
		vTaskDelay(pdMS_TO_TICKS(20));
		esp_restart();
	} else if (!app->run(w, n)) {
		(void)sdr_console_write(w[0], strlen(w[0]));
		put(": command not found");
	}
}

void lab_shell_run(const struct lab_shell *app)
{
	size_t len = 0, received = 0;	/* received counts past the buffer: a too long line is refused */
	bool after_cr = false, echoed = false;

	prompt();
	for (;;) {
		const int ch = sdr_console_getc();
		if (ch < 0) {
			if (echoed) sdr_console_sync();
			echoed = false;
			vTaskDelay(pdMS_TO_TICKS(10));
			continue;
		}
		if (ch == '\n' && after_cr) {
			after_cr = false;
			continue;
		}
		after_cr = ch == '\r';
		if (ch == '\r' || ch == '\n') {
			line[len] = '\0';
			(void)sdr_console_write("\n", 1);
			if (received >= sizeof(line)) put("line too long");
			else run(app, line);
			len = received = 0;
			echoed = false;
			prompt();
		} else if (ch == 0x03) {	/* Ctrl-C */
			memset(line, 0, sizeof(line));
			len = received = 0;
			(void)sdr_console_write("\n", 1);
			prompt();
			echoed = false;
		} else if (ch == 0x08 || ch == 0x7f) {
			if (len && received == len) {
				len--;
				received--;
				(void)sdr_console_write("\b \b", 3);
				echoed = true;
			}
		} else if (ch >= 0x20 || ch == '\t') {
			if (received < sizeof(line) - 1) line[len++] = (char)ch;
			received++;
			const char c = (char)ch;
			(void)sdr_console_write(&c, 1);
			echoed = true;
		}
	}
}
