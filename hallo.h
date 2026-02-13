#include <Arduino.h>
#include "driver/twai.h"

// Event Bits for state control
#define BIT_PAUSE     (1 << 0)
#define BIT_INTERRUPT (1 << 1)

// CAN IDs
#define ID_ASSIGN          0x05
#define ID_CANCEL_SPECIFIC 0x10
#define ID_PAUSE_CMD       0x11
#define ID_RESUME_CMD      0x12
#define ID_STATUS_FEEDBACK 0x20

// Task Structure
struct WorkOrder {
    uint8_t taskID;
    int parameter;
};

// Global State
QueueHandle_t workQueue;
EventGroupHandle_t taskEvents;
uint8_t currentRunningID = 0;   // Tracks which ID is active
uint8_t pendingCancelID = 0;    // Tracks which ID needs to stop

void sendFeedback(uint8_t taskID, uint8_t statusByte) {
    twai_message_t tx_msg;
    tx_msg.identifier = ID_STATUS_FEEDBACK;
    tx_msg.data_length_code = 2;
    tx_msg.data[0] = taskID;     // Which task is talking
    tx_msg.data[1] = statusByte;  // What happened
    twai_transmit(&tx_msg, pdMS_TO_TICKS(10));
}

/**
 * @brief Universal Synchronization Point
 * Checks for ID-specific cancellation and global pause/interrupts.
 */
bool pausePoint() {
    // 1. Check if the specific running ID has been marked for cancellation
    if (pendingCancelID != 0 && pendingCancelID == currentRunningID) {
        pendingCancelID = 0; // Reset cancel request
        return false; 
    }

    EventBits_t status = xEventGroupGetBits(taskEvents);

    if (status & BIT_INTERRUPT) {
        sendFeedback(currentRunningID, 0xEE); // Exception feedback
        xEventGroupClearBits(taskEvents, BIT_INTERRUPT);
    }

    if (status & BIT_PAUSE) {
        sendFeedback(currentRunningID, 0xBB); // Paused feedback
        while (xEventGroupGetBits(taskEvents) & BIT_PAUSE) {
            // Check for cancel even while paused
            if (pendingCancelID == currentRunningID) return false;
            vTaskDelay(pdMS_TO_TICKS(50)); 
        }
        sendFeedback(currentRunningID, 0xAA); // Resumed feedback
    }

    return true;
}

// --- Specific Routine Functions ---

void motorFunction(int distance) {
    for (int i = 0; i < distance; i++) {
        if (!pausePoint()) {
            sendFeedback(currentRunningID, 0xFF); // Cancelled feedback
            return;
        }
        Serial.printf("Motor ID %d: Step %d\n", currentRunningID, i);
        vTaskDelay(pdMS_TO_TICKS(100));
    }
    sendFeedback(currentRunningID, 0x01); // Success
}

void lightFunction(int brightness) {
    for (int i = 0; i < 10; i++) {
        if (!pausePoint()) {
            sendFeedback(currentRunningID, 0xFF);
            return;
        }
        Serial.printf("Light ID %d: Level %d\n", currentRunningID, brightness);
        vTaskDelay(pdMS_TO_TICKS(200));
    }
    sendFeedback(currentRunningID, 0x01);
}

// --- Threads ---

void workerTask(void *pvParameters) {
    WorkOrder currentOrder;
    while (true) {
        // Block until a new WorkOrder arrives in the queue
        if (xQueueReceive(workQueue, &currentOrder, portMAX_DELAY)) {
            currentRunningID = currentOrder.taskID;
            
            // Interface logic: Match ID to function
            // (e.g., IDs 1-10 are motors, 11-20 are lights)
            if (currentOrder.taskID <= 10) {
                motorFunction(currentOrder.parameter);
            } else {
                lightFunction(currentOrder.parameter);
            }
            
            currentRunningID = 0; // Clear active ID when done
        }
    }
}

void canListenerTask(void *pvParameters) {
    twai_message_t rx_msg;
    while (true) {
        if (twai_receive(&rx_msg, portMAX_DELAY) == ESP_OK) {
            switch (rx_msg.identifier) {
                case ID_ASSIGN: {
                    WorkOrder newOrder = { rx_msg.data[0], rx_msg.data[1] };
                    xQueueSend(workQueue, &newOrder, portMAX_DELAY);
                    break;
                }
                case ID_CANCEL_SPECIFIC:
                    pendingCancelID = rx_msg.data[0]; // Mark this ID for death
                    break;
                case ID_PAUSE_CMD:
                    xEventGroupSetBits(taskEvents, BIT_PAUSE);
                    break;
                case ID_RESUME_CMD:
                    xEventGroupClearBits(taskEvents, BIT_PAUSE);
                    break;
            }
        }
    }
}

void setup() {
    Serial.begin(115200);
    
    // CAN Init
    twai_general_config_t g_config = TWAI_GENERAL_CONFIG_DEFAULT(GPIO_NUM_5, GPIO_NUM_4, TWAI_MODE_NORMAL);
    twai_timing_config_t t_config = TWAI_TIMING_CONFIG_500KBITS();
    twai_filter_config_t f_config = TWAI_FILTER_CONFIG_ACCEPT_ALL();
    twai_driver_install(&g_config, &t_config, &f_config);
    twai_start();

    // Sync Primitives
    workQueue = xQueueCreate(10, sizeof(WorkOrder));
    taskEvents = xEventGroupCreate();

    xTaskCreatePinnedToCore(workerTask, "Worker", 4096, NULL, 1, NULL, 0);
    xTaskCreatePinnedToCore(canListenerTask, "CAN", 4096, NULL, 2, NULL, 1);
}

void loop() { vTaskDelete(NULL); }