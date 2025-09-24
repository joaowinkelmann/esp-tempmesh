#pragma once

#include "esp_err.h"
#include "sensor/sensor.h"

#define MESH_MAX_HOPS 4
#define MESH_DATA_BUCKET_SIZE 4096 // 4KB bucket for readings

#define MESH_PACKET_TYPE_FRAGMENT     0x0F // ESP-NOW fragment packet
#define MESH_PACKET_TYPE_DATA_RELAY   0x10 // Data being relayed by a worker
#define MESH_PACKET_TYPE_ROUTE_ADV    0x11 // Route advertisement from a node that can reach the controller
#define MESH_PACKET_TYPE_ACK_RELAY    0x12 // An ACK being relayed back to the originator
#define MESH_PACKET_TYPE_TIME_SYNC    0x13 // A time sync packet from the controller

typedef struct {
    uint8_t type;
    uint8_t original_sender_mac[6];
    uint8_t hops;
} __attribute__((packed)) mesh_packet_header_t;

typedef struct {
    uint8_t mac[6];
    uint8_t hops;
    uint64_t last_seen;
} mesh_route_t;

typedef struct {
    uint8_t data[MESH_DATA_BUCKET_SIZE];
    size_t len;
    size_t own_readings_len;
} mesh_bucket_t;

/**
 * @brief Initializes the mesh manager.
 */
esp_err_t mesh_manager_init(void);

/**
 * @brief Deinitializes the mesh manager.
 */
void mesh_manager_deinit(void);

/**
 * @brief Adds a sensor reading to the bucket. Prioritizes own readings.
 * @param reading The sensor reading to add.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the bucket is full.
 */
esp_err_t mesh_manager_add_reading(const sensor_reading_t *reading);

/**
 * @brief Adds peer data to the bucket.
 * @param data The data from a peer.
 * @param len The length of the data.
 * @return ESP_OK on success, ESP_ERR_NO_MEM if the bucket is full.
 */
esp_err_t mesh_manager_add_peer_data(const uint8_t *data, size_t len);

/**
 * @brief Gets the current data bucket.
 * @return Pointer to the mesh data bucket.
 */
mesh_bucket_t* mesh_manager_get_bucket(void);

/**
 * @brief Clears the data bucket.
 * @param sent_by_peer If true, it means a peer has relayed the data.
 */
void mesh_manager_clear_bucket(bool sent_by_peer);

/**
 * @brief Synchronizes the device's internal clock with the controller's time.
 * @param timestamp The timestamp from the controller.
 */
void mesh_manager_sync_time(time_t timestamp);

/**
 * @brief Gets the next scheduled wake-up time.
 * @return The next wake-up time as a Unix timestamp.
 */
time_t mesh_manager_get_next_wakeup_time(int interval_seconds);

/**
 * @brief Handles incoming mesh data from another node.
 * @param mac_addr The MAC address of the sender.
 * @param data The received data.
 * @param data_len The length of the data.
 */
void mesh_manager_handle_incoming_data(const uint8_t *mac_addr, const uint8_t *data, int data_len);

/**
 * @brief Finds the best route to the controller.
 * @return Pointer to the best route, or NULL if no route is found.
 */
mesh_route_t* mesh_manager_find_route_to_controller(void);

/**
 * @brief Sets the debug flag to force multi-hop behavior.
 * @param force_multi_hop If true, the worker will ignore direct messages from the controller.
 */
void mesh_manager_set_force_multi_hop(bool force_multi_hop);

/**
 * @brief Gets the MAC address of the controller.
 * @return Pointer to the controller's MAC address, or NULL if not known.
 */
const uint8_t* mesh_manager_get_controller_mac(void);

/* Check if the mesh manager is initialized */
bool mesh_manager_is_initialized(void);