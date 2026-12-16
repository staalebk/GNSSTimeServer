#define _DEFAULT_SOURCE
#include <assert.h>
#include <stdbool.h>
#include <stdint.h>
#include <stdio.h>
#include <string.h>
#include <arpa/inet.h>
#include <stdatomic.h>

/* Minimal NVS mock: exercise boot defaults, persisted values, invalid blobs,
 * and unavailable storage without erasing unrelated NVS namespaces. */
#define DEVICE_HOSTNAME "test-clock"
#define PTP_TRANSPORT_UDP_IPV4 1
#define ESP_OK 0
#define NVS_READONLY 0
typedef int esp_err_t;
typedef int nvs_handle_t;
typedef void *SemaphoreHandle_t;
static unsigned char stored[128];
static size_t stored_size;
static bool available = true;
static SemaphoreHandle_t xSemaphoreCreateMutex(void) { return (void *)1; }
static int nvs_flash_init(void) { return available ? 0 : -1; }
static int nvs_open(const char *ns, int mode, nvs_handle_t *h)
{ (void)ns; (void)mode; *h = 1; return stored_size ? 0 : -1; }
static int nvs_get_blob(nvs_handle_t h, const char *key, void *out, size_t *size)
{ (void)h; (void)key; if (*size < stored_size) return -1;
  memcpy(out, stored, stored_size); *size = stored_size; return 0; }
static void nvs_close(nvs_handle_t h) { (void)h; }
#include "../main/device_settings.h"

int main(void)
{
    settings_load();
    assert(settings_valid(&g_settings));
    assert(g_settings.udp == 1 && g_settings_nvs_ready);
    assert(settings_interval_ms(-3) == 125 && settings_interval_ms(4) == 16000);
    device_settings_t good = g_settings;
    good.udp = 0; good.domain = 42; good.sync_log = -3; good.announce_log = 4;
    strcpy(good.hostname, "clock-42");
    memcpy(stored, &good, sizeof(good)); stored_size = sizeof(good);
    settings_load(); assert(g_settings.domain == 42 && g_settings.udp == 0);
    assert(!strcmp(g_settings.hostname, "clock-42"));
    device_settings_t bad = good;
    bad.sync_log = 3; bad.announce_log = 2; assert(!settings_valid(&bad));
    bad = good; bad.sync_log = -4; assert(!settings_valid(&bad));
    bad = good; bad.udp = 2; assert(!settings_valid(&bad));
    bad = good; strcpy(bad.hostname, "-bad"); assert(!settings_valid(&bad));
    bad = good; memset(bad.hostname, 'x', sizeof(bad.hostname)); assert(!settings_valid(&bad));
    const char *ips[] = {"127.0.0.1", "224.1.1.1", "192.168.1.0", "192.168.1.255", "192.168.1", "192.168.001.2", "1.2.3.999", "1", ""};
    for (unsigned i = 0; i < sizeof(ips)/sizeof(ips[0]); i++) {
        bad = good; strcpy(bad.ip, ips[i]); assert(!settings_valid(&bad));
    }
    bad = good; strcpy(bad.netmask, "255.0.255.0"); assert(!settings_valid(&bad));
    bad = good; strcpy(bad.gateway, "10.0.0.1"); assert(!settings_valid(&bad));
    bad = good; strcpy(bad.gateway, "0.0.0.0"); assert(settings_valid(&bad));
    bad.version = 99; memcpy(stored, &bad, sizeof(bad));
    settings_load(); assert(!strcmp(g_settings.hostname, DEVICE_HOSTNAME));
    available = false; settings_load(); assert(!g_settings_nvs_ready);
    assert(settings_valid(&g_settings));
    assert(!atomic_load(&g_seed_clear_pending));
    puts("PASS: settings validation, rate bounds, NVS reload, invalid blob and unavailable NVS");
}
