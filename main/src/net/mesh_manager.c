#include "net/mesh_manager.h"
#include "esp_log.h"
#include "esp_system.h"
#include "esp_mac.h"
#include "esp_timer.h"
#include "string.h"
#include "time.h"
#include "sys/time.h"
#include "nvs.h"
#include "net/espnow_manager.h"
#include "esp_wifi.h"

#define TAG "MESH_MGR"
#define ACK_PREFIX "ACK:"

#define MAX_ROUTES 16
#define ROUTE_TIMEOUT_MS 300000 // 5 minutes

// Static variables for the mesh manager state
static mesh_bucket_t s_data_bucket;
static mesh_route_t s_routing_table[MAX_ROUTES];
static int s_route_count = 0;
static uint8_t s_controller_mac[6];
static bool s_controller_mac_known = false;
static bool s_force_multi_hop = false;
static uint8_t s_own_mac[6];
static bool s_inited = false;

extern RTC_DATA_ATTR bool time_is_set;
extern RTC_DATA_ATTR int device_wakeUpInterval;

bool mesh_manager_is_initialized(void) {
    return s_inited;
}

esp_err_t mesh_manager_init(void) {
    if (s_inited) {
        return ESP_OK;
    }
    ESP_LOGI(TAG, "Initializing Mesh Manager...");
    memset(&s_data_bucket, 0, sizeof(s_data_bucket));
    memset(s_routing_table, 0, sizeof(s_routing_table));
    s_route_count = 0;
    esp_wifi_get_mac(WIFI_IF_STA, s_own_mac);

    // Load controller MAC from NVS if available
    nvs_handle_t nvs;
    if (nvs_open("device", NVS_READONLY, &nvs) == ESP_OK) {
        char mac_str[24] = {0};
        size_t l = sizeof(mac_str);
        if (nvs_get_str(nvs, "controller_mac", mac_str, &l) == ESP_OK && mac_str[0]) {
            int v[6];
            if (sscanf(mac_str, "%x:%x:%x:%x:%x:%x", &v[0], &v[1], &v[2], &v[3], &v[4], &v[5]) == 6) {
                for (int i = 0; i < 6; i++) s_controller_mac[i] = (uint8_t)v[i];
                s_controller_mac_known = true;
                ESP_LOGI(TAG, "Loaded controller MAC " MACSTR " from NVS.", MAC2STR(s_controller_mac));
            }
        }
        nvs_close(nvs);
    }

    s_inited = true;
    return ESP_OK;
}

void mesh_manager_deinit(void) {
    if (!s_inited) return;
    s_inited = false;
    ESP_LOGI(TAG, "Deinitialized Mesh Manager.");
}

esp_err_t mesh_manager_add_reading(const sensor_reading_t *reading) {
    if (!reading) return ESP_ERR_INVALID_ARG;

    size_t required_space = sizeof(sensor_reading_t);
    if (s_data_bucket.len + required_space > MESH_DATA_BUCKET_SIZE) {
        ESP_LOGE(TAG, "Data bucket full. Cannot add own reading.");
        return ESP_ERR_NO_MEM;
    }

    // Insert own reading at the beginning of the peer data section
    memmove(s_data_bucket.data + s_data_bucket.own_readings_len + required_space,
            s_data_bucket.data + s_data_bucket.own_readings_len,
            s_data_bucket.len - s_data_bucket.own_readings_len);

    memcpy(s_data_bucket.data + s_data_bucket.own_readings_len, reading, required_space);
    s_data_bucket.own_readings_len += required_space;
    s_data_bucket.len += required_space;

    ESP_LOGI(TAG, "Added own reading. Bucket size: %d bytes (own: %d).", s_data_bucket.len, s_data_bucket.own_readings_len);
    return ESP_OK;
}

esp_err_t mesh_manager_add_peer_data(const uint8_t *data, size_t len) {
    if (!data || len == 0) return ESP_ERR_INVALID_ARG;

    // Check if there is space, leaving some buffer for own readings if bucket is getting full
    size_t available_space = MESH_DATA_BUCKET_SIZE - s_data_bucket.len;
    if (len > available_space) {
        ESP_LOGW(TAG, "Not enough space for peer data. Have %d, need %d. Discarding.", available_space, len);
        return ESP_ERR_NO_MEM;
    }

    memcpy(s_data_bucket.data + s_data_bucket.len, data, len);
    s_data_bucket.len += len;
    ESP_LOGI(TAG, "Added peer data (%d bytes). Bucket size: %d bytes.", len, s_data_bucket.len);
    return ESP_OK;
}

mesh_bucket_t* mesh_manager_get_bucket(void) {
    return &s_data_bucket;
}

void mesh_manager_clear_bucket(bool sent_by_peer) {
    if (sent_by_peer) {
        ESP_LOGI(TAG, "Peer has relayed our data. Clearing bucket.");
    } else {
        ESP_LOGI(TAG, "Data sent to controller successfully. Clearing bucket.");
    }
    memset(&s_data_bucket, 0, sizeof(s_data_bucket));
}

void mesh_manager_sync_time(time_t timestamp) {
    struct timeval tv = { .tv_sec = timestamp };
    settimeofday(&tv, NULL);
    time_is_set = true;
    ESP_LOGI(TAG, "Time synchronized via mesh to: %lld", (long long)timestamp);
}

time_t mesh_manager_get_next_wakeup_time(int interval_seconds) {
    if (!time_is_set) {
        return 0; // Cannot schedule without a synchronized clock
    }
    time_t now;
    time(&now);

    // Align to the interval boundary
    time_t next_slot = ((now / interval_seconds) + 1) * interval_seconds;
    return next_slot;
}

static void update_route(const uint8_t* mac, uint8_t hops) {
    int64_t now_ms = esp_timer_get_time() / 1000;
    for (int i = 0; i < s_route_count; i++) {
        if (memcmp(s_routing_table[i].mac, mac, 6) == 0) {
            // Update existing route if new path is shorter
            if (hops < s_routing_table[i].hops) {
                s_routing_table[i].hops = hops;
                ESP_LOGI(TAG, "Updated route to " MACSTR " with better hop count: %d", MAC2STR(mac), hops);
            }
            s_routing_table[i].last_seen = now_ms;
            return;
        }
    }

    // Add new route if table is not full
    if (s_route_count < MAX_ROUTES) {
        memcpy(s_routing_table[s_route_count].mac, mac, 6);
        s_routing_table[s_route_count].hops = hops;
        s_routing_table[s_route_count].last_seen = now_ms;
        s_route_count++;
        ESP_LOGI(TAG, "Added new route to " MACSTR " with hop count: %d", MAC2STR(mac), hops);
    }
}

void mesh_manager_handle_incoming_data(const uint8_t *mac_addr, const uint8_t *data, int data_len) {
    // --- REVISED LOGIC V2 ---

    if (!data || data_len <= 0) {
        return;
    }

    // First, check for special packets that are NOT standard mesh packets.
    
    // 1. Ignore Controller Beacons ("CTRL|...")
    if (data_len > strlen("CTRL|") && strncmp((const char*)data, "CTRL|", strlen("CTRL|")) == 0) {
        ESP_LOGD(TAG, "Ignoring controller beacon from " MACSTR, MAC2STR(mac_addr));
        return;
    }

    // 2. Handle direct ACK from controller
    if (s_controller_mac_known && memcmp(mac_addr, s_controller_mac, 6) == 0) {
        if (data_len > strlen(ACK_PREFIX) && strncmp((const char*)data, ACK_PREFIX, strlen(ACK_PREFIX)) == 0) {
            ESP_LOGI(TAG, "Direct ACK from controller received.");
            mesh_manager_clear_bucket(false);
            // Optional: Parse config from ACK if needed in the future
            return; // Packet handled
        }
    }

    // Now, check for standard mesh packets. They must have a valid type and size.
    uint8_t packet_type = data[0];

    // 3. Handle Time Sync Packet
    if (packet_type == MESH_PACKET_TYPE_TIME_SYNC) {
        if (data_len == (1 + sizeof(time_t))) {
            time_t timestamp;
            memcpy(&timestamp, data + 1, sizeof(time_t));
            mesh_manager_sync_time(timestamp);
        }
        return; // Packet handled
    }

    // 4. Handle other mesh packets that have a full header
    if (data_len >= sizeof(mesh_packet_header_t)) {
        const mesh_packet_header_t* header = (const mesh_packet_header_t*)data;
        update_route(mac_addr, header->hops);

        switch (header->type) {
            case MESH_PACKET_TYPE_DATA_RELAY: {
                ESP_LOGI(TAG, "Received data relay from " MACSTR, MAC2STR(mac_addr));
                const uint8_t* payload = data + sizeof(mesh_packet_header_t);
                int payload_len = data_len - sizeof(mesh_packet_header_t);
                mesh_manager_add_peer_data(payload, payload_len);
                break;
            }
            case MESH_PACKET_TYPE_ROUTE_ADV: {
                ESP_LOGI(TAG, "Received route advertisement from " MACSTR " (hops to controller: %d)", MAC2STR(mac_addr), header->hops);
                // The route is already updated by update_route()
                break;
            }
            case MESH_PACKET_TYPE_ACK_RELAY: {
                if (memcmp(header->original_sender_mac, s_own_mac, 6) == 0) {
                    ESP_LOGI(TAG, "Received relayed ACK for our data from " MACSTR, MAC2STR(mac_addr));
                    mesh_manager_clear_bucket(true);
                }
                break;
            }
            default:
                ESP_LOGW(TAG, "Received unknown mesh packet type 0x%02X from " MACSTR, header->type, MAC2STR(mac_addr));
                break;
        }
        return; // Packet handled
    }

    // If it falls through all checks, it's an unknown format.
    ESP_LOGW(TAG, "Ignoring unhandled packet (len=%d) from " MACSTR, data_len, MAC2STR(mac_addr));
}

mesh_route_t* mesh_manager_find_route_to_controller(void) {
    if (!s_controller_mac_known) {
        ESP_LOGW(TAG, "Cannot find route, controller MAC unknown.");
        return NULL;
    }

    // Route 0: Direct connection to controller
    static mesh_route_t direct_route;
    if (!s_force_multi_hop) {
        memcpy(direct_route.mac, s_controller_mac, 6);
        direct_route.hops = 0; // 0 hops means direct
        direct_route.last_seen = esp_timer_get_time() / 1000;
        return &direct_route;
    }

    // Find best multi-hop route
    mesh_route_t* best_route = NULL;
    int64_t now_ms = esp_timer_get_time() / 1000;

    for (int i = 0; i < s_route_count; i++) {
        // Prune stale routes
        if (now_ms - s_routing_table[i].last_seen > ROUTE_TIMEOUT_MS) {
            ESP_LOGI(TAG, "Pruning stale route to " MACSTR, MAC2STR(s_routing_table[i].mac));
            s_route_count--;
            memmove(&s_routing_table[i], &s_routing_table[i+1], (s_route_count - i) * sizeof(mesh_route_t));
            i--; // Re-check this index
            continue;
        }

        if (!best_route || s_routing_table[i].hops < best_route->hops) {
            best_route = &s_routing_table[i];
        }
    }

    if (best_route) {
        ESP_LOGI(TAG, "Found best multi-hop route via " MACSTR " (%d hops)", MAC2STR(best_route->mac), best_route->hops);
    } else {
        ESP_LOGW(TAG, "No active multi-hop routes found.");
    }

    return best_route;
}

void mesh_manager_set_force_multi_hop(bool force_multi_hop) {
    s_force_multi_hop = force_multi_hop;
    if (s_force_multi_hop) {
        ESP_LOGW(TAG, "DEBUG: Forcing multi-hop. Direct communication with controller is disabled.");
    } else {
        ESP_LOGI(TAG, "DEBUG: Multi-hop not forced. Direct communication with controller is enabled.");
    }
}

const uint8_t* mesh_manager_get_controller_mac(void) {
    return s_controller_mac_known ? s_controller_mac : NULL;
}