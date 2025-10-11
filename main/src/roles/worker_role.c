#include "roles/worker_role.h"
#include "esp_log.h"
#include "sensor/sensor.h"
#include "net/espnow_manager.h"
#include "storage/batch_store.h"
#include "net/rest_client.h"
#include "esp_sntp.h"
#include "nvs.h"
#include "esp_wifi.h"
#include "esp_mac.h"
#include "esp_sleep.h"
#include "roles/role_manager.h"
#include "net/wifi_manager.h"
#include "indicator/led_indicator.h"
#include "net/mesh_manager.h" // <-- NEW: Include mesh manager
#include "storage/batch_store.h" // <-- Ensure batch_store is included

// Forward declare (temporarily reusing code from sensornest.c until fully moved)
extern bool send_batched_data(void);
extern void perform_sensor_reading(void);
extern void simulate_or_sleep(uint64_t secs);

#define TIME_SYNC_PREFIX "TIME:"
#define ACK_PREFIX "ACK:"

static const char *TAG_WR = "WORKER_ROLE";

static bool s_debug = false;
static bool s_ack_received = false; // Flag to track ACK reception
static bool s_force_multi_hop = false; // <-- NEW: Debug flag

extern RTC_DATA_ATTR bool time_is_set;
extern RTC_DATA_ATTR bool device_config_initialized;
extern RTC_DATA_ATTR int device_readingsPerBatch;
extern RTC_DATA_ATTR int device_wakeUpInterval;
RTC_DATA_ATTR time_t next_wakeup_time = 0; // <-- NEW: For synchronized sleep

/* Hooks implemented in sensornest.c we still reuse */
extern bool send_batched_data(void);          // will be internalized later
extern void perform_sensor_reading(void);     // same
extern void simulate_or_sleep(uint64_t secs); // same

void worker_role_set_debug(bool enabled) { s_debug = enabled; }

void worker_role_set_force_multi_hop(bool enabled) {
    s_force_multi_hop = enabled;
    if (mesh_manager_is_initialized()) {
        mesh_manager_set_force_multi_hop(enabled);
    }
}

static void worker_send_cb(const uint8_t *mac_addr, esp_now_send_status_t status) {
    // This callback remains useful for logging send status
    if (status == ESP_NOW_SEND_SUCCESS) {
        ESP_LOGI(TAG_WR, "SUCCESS: ESPNOW packet sent to " MACSTR, MAC2STR(mac_addr));
    } else {
        ESP_LOGW(TAG_WR, "FAIL: ESPNOW send failed to " MACSTR, MAC2STR(mac_addr));
    }
}

static void worker_recv_cb(const espnow_mgr_event_recv_cb_t *recv_info) {
    // --- NEW: All incoming data is now handled by the mesh manager ---
    mesh_manager_handle_incoming_data(recv_info->mac_addr, recv_info->data, recv_info->data_len);

    /*
    // --- OLD LOGIC (COMMENTED OUT FOR REFERENCE) ---
    // Check for new ACK message from controller: ACK:<timestamp>:<batch>:<interval>
    if (recv_info->data_len > strlen(ACK_PREFIX) && strncmp((const char*)recv_info->data, ACK_PREFIX, strlen(ACK_PREFIX)) == 0) {
        long long ts_ll = 0;
        int batch = 0, interval = 0;
        const char *body = (const char*)recv_info->data + strlen(ACK_PREFIX);
        if (sscanf(body, "%lld:%d:%d", &ts_ll, &batch, &interval) == 3) {
            if (ts_ll > 0) {
                struct timeval tv = { .tv_sec = (time_t)ts_ll };
                settimeofday(&tv, NULL);
                time_is_set = true;
            }
            if (batch > 0) device_readingsPerBatch = batch;
            if (interval > 0) device_wakeUpInterval = interval;
            device_config_initialized = true;
            ESP_LOGI(TAG_WR, "SUCCESS: Received ACK from controller. Time set, config updated (batch=%d, interval=%d).",
                     device_readingsPerBatch, device_wakeUpInterval);
            s_ack_received = true; // Set flag on successful ACK
            
            // Flash green to indicate successful communication
            if (s_debug) {
                led_indicator_flash_success();
            }
        }
        return;
    }

    // Check for legacy time sync message from controller
    if (recv_info->data_len > strlen(TIME_SYNC_PREFIX) && strncmp((const char*)recv_info->data, TIME_SYNC_PREFIX, strlen(TIME_SYNC_PREFIX)) == 0) {
        const char *ts_str = (const char*)recv_info->data + strlen(TIME_SYNC_PREFIX);
        time_t ts = atoll(ts_str);
        if (ts > 0) {
            struct timeval tv = { .tv_sec = ts };
            settimeofday(&tv, NULL);
            time_is_set = true;
            ESP_LOGI(TAG_WR, "Time synced from controller: %s", ts_str);
        }
    }
    */
}

static void ensure_time(void) {
    if (time_is_set) return;
    ESP_LOGI(TAG_WR, "Syncing SNTP time...");
    esp_sntp_setoperatingmode(SNTP_OPMODE_POLL);
    esp_sntp_setservername(0, "pool.ntp.org");
    esp_sntp_init();
    int retry = 0;
    while (esp_sntp_get_sync_status() == SNTP_SYNC_STATUS_RESET && ++retry < 15) {
        vTaskDelay(pdMS_TO_TICKS(2000));
    }
    if (retry < 15) { time_is_set = true; ESP_LOGI(TAG_WR, "Time synced."); }
    else ESP_LOGW(TAG_WR, "Time sync failed.");
}

static void fetch_remote_config(void) {
    if (device_config_initialized) return;
    char user_email[128], user_pass[128];
    if (rc_load_creds(user_email, sizeof(user_email), user_pass, sizeof(user_pass)) &&
        rc_login(user_email, user_pass, true) == ESP_OK) {
        char *device_json = NULL;
        if (rc_get_device_by_mac(NULL, &device_json) == ESP_OK && device_json) {
            int batch = -1, interval = -1;
            rc_extract_device_config(device_json, &batch, &interval);
            free(device_json);
            if (batch > 0) device_readingsPerBatch = batch;
            if (interval > 0) device_wakeUpInterval = interval;
            device_config_initialized = true;
            ESP_LOGI(TAG_WR, "Applied remote config: readingsPerBatch=%d wakeUpInterval=%d",
                     device_readingsPerBatch, device_wakeUpInterval);
        }
    }
}

static void load_controller_binding(void) {
    nvs_handle_t nvs;
    if (nvs_open("device", NVS_READONLY, &nvs) == ESP_OK) {
        char mac_str[24]={0};
        size_t l = sizeof(mac_str);
        if (nvs_get_str(nvs,"controller_mac", mac_str, &l) == ESP_OK && mac_str[0]) {
            int v[6];
            if (sscanf(mac_str,"%x:%x:%x:%x:%x:%x",&v[0],&v[1],&v[2],&v[3],&v[4],&v[5])==6) {
                uint8_t mac[6];
                for (int i=0;i<6;i++) mac[i]=(uint8_t)v[i];
                espnow_manager_set_controller_mac(mac);
                ESP_LOGI(TAG_WR, "Loaded controller MAC %s for unicast.", mac_str);
            }
        }
        uint8_t ch = 0;
        if (nvs_get_u8(nvs, "controller_ch", &ch) == ESP_OK && ch > 0) {
            espnow_manager_set_fixed_channel(ch);
            ESP_LOGI(TAG_WR, "Loaded controller channel %d.", ch);
        }
        char name[33]={0}; l=sizeof(name);
        if (nvs_get_str(nvs,"name", name, &l) == ESP_OK) {
            ESP_LOGI(TAG_WR, "Worker name: %s", name);
        }
        nvs_close(nvs);
    }
}

esp_err_t worker_role_start(void) {
    ESP_LOGI(TAG_WR, "Worker role starting (debug=%d, force_multi_hop=%d).", s_debug, s_force_multi_hop);

    // --- INITIALIZATION (largely the same) ---
    espnow_manager_init();
    mesh_manager_init(); // <-- NEW: Init mesh manager
    mesh_manager_set_force_multi_hop(s_force_multi_hop); // Apply debug flag

    esp_wifi_set_protocol(WIFI_IF_STA, WIFI_PROTOCOL_LR);
    ESP_ERROR_CHECK(esp_wifi_set_max_tx_power(48));
    espnow_manager_register_callbacks(worker_send_cb, worker_recv_cb);
    espnow_manager_config_role(false);
    espnow_manager_enable_power_saving();

    int8_t power = 0;
    esp_wifi_get_max_tx_power(&power);
    ESP_LOGI(TAG_WR, "ESP-NOW started with power set to %d (0.25 dBm).", power);

    load_controller_binding();

    if (s_debug) {
        led_indicator_init();
    }

    // --- NEW MESH-BASED MAIN LOGIC ---
    // This logic runs once in production (deep sleep) or loops in debug mode.
    for (;;) {
        if (s_debug) {
            led_indicator_flash_worker_debug();
        }

        // 1. Perform sensor reading and add to our local bucket
        sensor_reading_t reading;
        if (sensor_read_once(s_debug, &reading) == ESP_OK) {
            // We still use mesh_manager to bucket readings, especially if we add peer data later
            mesh_manager_add_reading(&reading);
        }

        // 2. Find a route to the controller (direct or via a peer)
        mesh_route_t* route = mesh_manager_find_route_to_controller();
        if (route) {
            mesh_bucket_t* bucket = mesh_manager_get_bucket();
            if (bucket->len > 0) {
                // --- NEW: Convert binary bucket data to JSON before sending ---
                batch_store_clear(); // Clear temporary batch store
                int num_readings = bucket->len / sizeof(sensor_reading_t);
                for (int i = 0; i < num_readings; i++) {
                    sensor_reading_t* r = (sensor_reading_t*)(bucket->data + (i * sizeof(sensor_reading_t)));
                    batch_store_add(r);
                }

                char* json_payload = NULL;
                if (batch_store_build_json(&json_payload) == ESP_OK && json_payload) {
                    ESP_LOGI(TAG_WR, "Built JSON payload to send: %s", json_payload); // <-- ADDED LOG

                    // If we are sending direct (hops=0), we can just send the raw JSON data.
                    if (route->hops == 0) {
                        espnow_manager_send_to_mac(route->mac, (uint8_t*)json_payload, strlen(json_payload));
                    } else {
                        // For relayed packets, we need to wrap the JSON in our mesh packet format.
                        size_t payload_len = strlen(json_payload);
                        size_t packet_len = sizeof(mesh_packet_header_t) + payload_len;
                        uint8_t* packet_buf = malloc(packet_len);
                        if (packet_buf) {
                            mesh_packet_header_t* header = (mesh_packet_header_t*)packet_buf;
                            header->type = MESH_PACKET_TYPE_DATA_RELAY;
                            header->hops = route->hops;
                            esp_wifi_get_mac(WIFI_IF_STA, header->original_sender_mac);
                            memcpy(packet_buf + sizeof(mesh_packet_header_t), json_payload, payload_len);
                            
                            espnow_manager_send_to_mac(route->mac, packet_buf, packet_len);
                            free(packet_buf);
                        }
                    }
                    free(json_payload);
                }
                // NOTE: We no longer wait for an ACK here. The mesh_manager will clear the
                // bucket when it receives a direct or relayed ACK.
            }
        } else {
            ESP_LOGW(TAG_WR, "No route to controller found. Buffering data.");
        }

        // 3. Calculate sleep time based on synchronized schedule
        int interval = device_wakeUpInterval > 0 ? device_wakeUpInterval : 60;
        time_t wakeup_time = mesh_manager_get_next_wakeup_time(interval);
        time_t now;
        time(&now);
        int64_t sleep_duration_s = wakeup_time > now ? (wakeup_time - now) : interval;

        ESP_LOGI(TAG_WR, "Next synchronized wakeup at %lld. Sleeping for %lld seconds.", (long long)wakeup_time, sleep_duration_s);
        
        if (!s_debug) {
            simulate_or_sleep(sleep_duration_s);
            // In production, simulate_or_sleep will deep sleep and not return.
        }
        
        // In debug mode, we just delay and loop.
        vTaskDelay(pdMS_TO_TICKS(sleep_duration_s * 1000));
        if (!s_debug) break; // Should be unreachable, but good practice.
    }

    return ESP_OK; // This is only reached in debug mode.
}