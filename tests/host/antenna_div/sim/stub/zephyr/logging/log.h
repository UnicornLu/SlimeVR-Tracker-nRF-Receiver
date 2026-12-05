/*
 * Minimal stand-in for <zephyr/logging/log.h>. Every log line lands in
 * antdiv_stub.log so tests can assert on it.
 */
#ifndef ANTDIV_STUB_LOG_H_
#define ANTDIV_STUB_LOG_H_

#define LOG_LEVEL_INF 3

void antdiv_stub_logf(const char *fmt, ...);

#define LOG_MODULE_REGISTER(...) extern int antdiv_stub_log_module
#define LOG_ERR(fmt, ...) antdiv_stub_logf("[err] " fmt "\n", ##__VA_ARGS__)
#define LOG_WRN(fmt, ...) antdiv_stub_logf("[wrn] " fmt "\n", ##__VA_ARGS__)
#define LOG_INF(fmt, ...) antdiv_stub_logf("[inf] " fmt "\n", ##__VA_ARGS__)

#endif /* ANTDIV_STUB_LOG_H_ */
