#ifndef AETHEROS_FS_H
#define AETHEROS_FS_H

#include <stdio.h>
#include <stdlib.h>
#include <string.h>
#include <stdint.h>
#include <stdbool.h>
#include <sys/stat.h>
#include <dirent.h>
#include <unistd.h>
#include "esp_spiffs.h"
#include "esp_log.h"
#include "aether_hal.h"     // ae_hal_safe_filename()
#include "aetheros_cron.h"  // ae_json_escape()

#define FS_BASE_PATH "/aetherfs"
#define MAX_FILE_SIZE 4096

static const char* TAG_FS = "AetherFS";
static char s_read_buf[MAX_FILE_SIZE];

// [SEC] SPIFFS object names are limited to 31 characters. Every entry point
// validates the name: no path separators, no "..", no leading '.', only
// [A-Za-z0-9._-]. A single leading '/' is tolerated for compatibility.
#define FS_NAME_MAX 31
static bool fs_name_ok(const char* name) {
    if (!name) return false;
    if (name[0] == '/') name++;
    return ae_hal_safe_filename(name, FS_NAME_MAX);
}

static bool fs_format_path(const char* name, char* out, size_t cap) {
    if (!fs_name_ok(name)) { if (cap) out[0] = '\0'; return false; }
    if (name[0] == '/') name++;
    snprintf(out, cap, "%s/%s", FS_BASE_PATH, name);
    return true;
}

// Write a file to flash storage
static bool fs_write(const char* name, const char* content, size_t len) {
    char path[64];
    if (!fs_format_path(name, path, sizeof(path))) {
        ESP_LOGE(TAG_FS, "Rejected unsafe file name");
        return false;
    }

    FILE* f = fopen(path, "wb");
    if (!f) {
        ESP_LOGE(TAG_FS, "Failed to open %s for writing", path);
        return false;
    }
    size_t written = fwrite(content, 1, len, f);
    fflush(f);
    fclose(f);
    return (written == len);
}

// Read a file into a caller-owned buffer (NUL-terminated). Returns bytes read or -1.
// Prefer this over fs_read(): the static buffer below is shared by every task.
static int fs_read_into(const char* name, char* buf, size_t cap) {
    if (!buf || cap == 0) return -1;
    buf[0] = '\0';
    char path[64];
    if (!fs_format_path(name, path, sizeof(path))) return -1;
    FILE* f = fopen(path, "rb");
    if (!f) return -1;
    size_t n = fread(buf, 1, cap - 1, f);
    fclose(f);
    buf[n] = '\0';
    return (int)n;
}

// Read a file from flash storage into static buffer
static const char* fs_read(const char* name) {
    char path[64];
    if (!fs_format_path(name, path, sizeof(path))) return NULL;

    FILE* f = fopen(path, "rb");
    if (!f) return NULL;

    size_t read_bytes = fread(s_read_buf, 1, sizeof(s_read_buf) - 1, f);
    fclose(f);
    s_read_buf[read_bytes] = '\0';
    return s_read_buf;
}

// Delete a file from flash storage
static bool fs_delete(const char* name) {
    char path[64];
    if (!fs_format_path(name, path, sizeof(path))) return false;
    return (unlink(path) == 0);
}

// Check if a file exists
static bool fs_exists(const char* name) {
    char path[64];
    if (!fs_format_path(name, path, sizeof(path))) return false;
    struct stat st;
    return (stat(path, &st) == 0);
}

// Get flash storage statistics
static void fs_get_stats(size_t* total, size_t* used) {
    *total = 0;
    *used = 0;
    esp_spiffs_info("storage", total, used);
}

// List all files in JSON format
static int fs_list_json(char* buf, size_t cap) {
    DIR* dir = opendir(FS_BASE_PATH);
    if (!dir) {
        snprintf(buf, cap, "[]");
        return 2;
    }

    // [SEC] snprintf returns the length it *wanted* to write; the old code added
    // that to `off`, so a long entry pushed off past cap and the next
    // snprintf(buf + off, cap - off, ...) got a wrapped size -> heap/stack overflow.
    if (cap < 3) { if (cap) buf[0] = '\0'; closedir(dir); return 0; }
    size_t off = 0;
    buf[off++] = '[';
    bool first = true;

    struct dirent* entry;
    while ((entry = readdir(dir)) != NULL) {
        if (entry->d_name[0] == '.') continue; // skip . and ..

        char path[128];
        snprintf(path, sizeof(path), "%s/%s", FS_BASE_PATH, entry->d_name);
        struct stat st;
        size_t fsize = 0;
        if (stat(path, &st) == 0) {
            fsize = (size_t)st.st_size;
        }

        char esc[96];
        ae_json_escape(entry->d_name, esc, sizeof(esc));   // names from older firmware may be unsafe
        char item[160];
        int n = snprintf(item, sizeof(item), "%s{\"name\":\"%s\",\"size\":%u}",
                         first ? "" : ",", esc, (unsigned int)fsize);
        if (n < 0 || (size_t)n + off + 2 > cap) break;     // keep room for "]" and NUL
        memcpy(buf + off, item, (size_t)n);
        off += (size_t)n;
        first = false;
    }
    closedir(dir);

    buf[off++] = ']';
    buf[off] = '\0';
    return (int)off;
}

// Initialize AetherFS on SPIFFS flash partition
static void fs_init(void) {
    ESP_LOGI(TAG_FS, "Initializing AetherFS (SPIFFS Flash Storage)...");

    esp_vfs_spiffs_conf_t conf = {
        .base_path = FS_BASE_PATH,
        .partition_label = "storage",
        .max_files = 16,
        .format_if_mount_failed = true
    };

    esp_err_t ret = esp_vfs_spiffs_register(&conf);
    if (ret != ESP_OK) {
        if (ret == ESP_FAIL) {
            ESP_LOGE(TAG_FS, "Failed to mount or format SPIFFS filesystem");
        } else if (ret == ESP_ERR_NOT_FOUND) {
            ESP_LOGE(TAG_FS, "Failed to find SPIFFS partition 'storage'");
        } else {
            ESP_LOGE(TAG_FS, "Failed to initialize SPIFFS (%s)", esp_err_to_name(ret));
        }
        return;
    }

    size_t total = 0, used = 0;
    fs_get_stats(&total, &used);
    ESP_LOGI(TAG_FS, "Partition size: total: %u KB, used: %u KB", (unsigned)(total / 1024), (unsigned)(used / 1024));

    // Seed default files if first boot
    if (!fs_exists("main.ae")) {
        const char* f1 = 
            "# Welcome to AetherOS on ESP32!\n"
            "import std.time\n"
            "fn main():\n"
            "    print(\"✦ AetherOS Kernel Active\")\n"
            "    print(f\"Uptime: {time.monotonic()} s\")\n";
        fs_write("main.ae", f1, strlen(f1));
    }

    if (!fs_exists("fib.ae")) {
        const char* f2 = 
            "# Fibonacci in Aether\n"
            "fn fib(n: Int) -> Int:\n"
            "    if n < 2:\n"
            "        return n\n"
            "    return fib(n - 1) + fib(n - 2)\n"
            "fn main():\n"
            "    for i in 0 .. 10:\n"
            "        print(f\"fib({i}) = {fib(i)}\")\n";
        fs_write("fib.ae", f2, strlen(f2));
    }

    if (!fs_exists("telemetry.ae")) {
        const char* f3 = 
            "# IoT Edge Telemetry & CAS Verification\n"
            "import std.crypto\n"
            "fn main():\n"
            "    payload := \"sensor_temp=24.5\"\n"
            "    print(f\"SHA-256: {crypto.sha256(payload)}\")\n";
        fs_write("telemetry.ae", f3, strlen(f3));
    }

    if (!fs_exists("daemon.ae")) {
        const char* f4 = 
            "# AetherOS Autonomous Background Daemon\n"
            "fn daemon_loop(tick: Int):\n"
            "    temp := 24.2 + float(tick % 5) * 0.1\n"
            "    print(f\"[Daemon Pulse {tick}] Telemetry reading: {temp} C\")\n";
        fs_write("daemon.ae", f4, strlen(f4));
    }

    if (!fs_exists("system.json")) {
        const char* f5 = 
            "{\"os\":\"AetherOS Nano\",\"version\":\"2.0.0\",\"arch\":\"ESP32 Xtensa LX6 @ 240MHz\",\"storage\":\"SPIFFS Flash CAS\"}\n";
        fs_write("system.json", f5, strlen(f5));
    }

    ESP_LOGI(TAG_FS, "AetherFS ready and mounted at %s", FS_BASE_PATH);
}

#endif // AETHEROS_FS_H
