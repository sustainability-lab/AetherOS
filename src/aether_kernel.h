/* aether_kernel: Aether functions exported by `ae build --shared` */
#ifndef AETHER_AETHER_KERNEL_H
#define AETHER_AETHER_KERNEL_H
#include <stdint.h>
#ifdef __cplusplus
extern "C" {
#endif
void aether_init(void);                 /* call once before anything else */
const char* aether_error(void);         /* the message of the last panic */
void aether_release(void);              /* frees the last Str result */
int aether_fn_ae_kernel_version(const char** out);   /* 0, or 1 after a panic */
int aether_fn_ae_kernel_banner(const char** out);   /* 0, or 1 after a panic */
int aether_fn_ae_fib(int64_t n, int64_t* out);   /* 0, or 1 after a panic */
int aether_fn_ae_cas_hash(const char* data, const char** out);   /* 0, or 1 after a panic */
int aether_fn_ae_format_telemetry(int64_t heap_free, int64_t uptime_s, int64_t fibers, const char** out);   /* 0, or 1 after a panic */
int aether_fn_ae_daemon_tick(int64_t tick, const char** out);   /* 0, or 1 after a panic */
int aether_fn_ae_cmd_dispatch(const char* cmd, const char* arg, const char** out);   /* 0, or 1 after a panic */
#ifdef __cplusplus
}
#endif
#endif
