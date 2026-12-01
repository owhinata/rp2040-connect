/* SPDX-License-Identifier: MIT */
/* The log: each line to the harness, formatted. */
#ifndef TELNET_REF_APP_LOG_H
#define TELNET_REF_APP_LOG_H
void harness_log(const char *level, const char *fmt, ...) __attribute__((format(printf, 2, 3)));
#define LOG_MODULE_REGISTER(name, level)
#define LOG_ERR(...) harness_log("err", __VA_ARGS__)
#define LOG_INF(...) harness_log("inf", __VA_ARGS__)
#endif
