#include <stdio.h>
#include "bsp/esp-bsp.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "freertos/semphr.h"
#include "freertos/queue.h"
#include "esp_log.h"
#include "lvgl.h"
#include "iot_button.h"
#include <button_gpio.h>
#include <button_adc.h>

uint8_t rgb565_to_gray(uint8_t high, uint8_t low) {
    uint16_t pixel = (high << 8) | low;
    uint8_t r = (pixel >> 11) & 0x1F;
    uint8_t g = (pixel >> 5) & 0x3F;
    uint8_t b = pixel & 0x1F;
    return (r * 76 + g * 150 + b * 30) >> 8;
}


// Motion detection function
bool detect_motion(const uint8_t* curr_buf, const uint8_t* prev_buf, int buf_size, int totalPixels, int& motion_frame_count, const int MOTION_FRAME_THRESHOLD) {
    int diff_count = 0;
    int total_diff = 0;
    for (uint32_t i = 0; i < buf_size; i += 2) {
        uint8_t curr_gray = rgb565_to_gray(curr_buf[i], curr_buf[i+1]);
        uint8_t prev_gray = rgb565_to_gray(prev_buf[i], prev_buf[i+1]);
        int diff = abs(curr_gray - prev_gray);
        total_diff += diff;
        if (diff > 50) diff_count++;
    }
    int avg_diff = total_diff / totalPixels;
    if (avg_diff > 20 && diff_count > totalPixels * 30 / 100) {
        motion_frame_count++;
        if (motion_frame_count >= MOTION_FRAME_THRESHOLD) {
            ESP_LOGI("main", "Confirmed motion. Capturing frame...");
            motion_frame_count = 0;
            // TODO: Save or process the frame here
        }
        return true;
    } else {
        motion_frame_count = 0;
        return false;
    }
}
// Synchronization objects and shared buffers
static uint8_t *cam_buff = NULL;
static uint8_t *prev_buff = NULL;
static uint32_t cam_buff_size = 0;
static SemaphoreHandle_t cam_mutex = NULL; // protect cam_buff access
static SemaphoreHandle_t frame_sem = NULL;  // signal display task a new frame is ready
static QueueHandle_t capture_queue = NULL; // button -> camera
static lv_obj_t *camera_canvas = NULL;

// Play button callback: send a capture request to the queue
static void play_btn_cb(void *arg, void *usr_data) {
    uint8_t one = 1;
    if (capture_queue) {
        // callback is not guaranteed to be in task context; use ISR-safe send if necessary
        BaseType_t xHigherPriorityTaskWoken = pdFALSE;
        xQueueSend(capture_queue, &one, 0);
        (void)xHigherPriorityTaskWoken;
    }
}

// Task function declarations
static void camera_task(void *arg);
static void display_task(void *arg);

// Camera task implementation
static void camera_task(void *arg) {
    bool first_frame = true;
    int totalPixels = BSP_LCD_H_RES * BSP_LCD_V_RES;
    int motion_frame_count = 0;
    const int MOTION_FRAME_THRESHOLD = 3;
    while (1) {
        camera_fb_t *pic = esp_camera_fb_get();
        if (pic) {
            // Motion detection using prev_buff (prev buffer)
            bool motion_detected = false;
            if (!first_frame) {
                motion_detected = detect_motion(pic->buf, prev_buff, cam_buff_size, totalPixels, motion_frame_count, MOTION_FRAME_THRESHOLD);
            } else {
                first_frame = false;
            }

            // Copy into shared buffer
            if (xSemaphoreTake(cam_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                memcpy(cam_buff, pic->buf, cam_buff_size);
                memcpy(prev_buff, pic->buf, cam_buff_size);
                xSemaphoreGive(cam_mutex);
            }

            // Return frame to driver
            esp_camera_fb_return(pic);

            // Byte-swap if needed
            if (BSP_LCD_BIGENDIAN) {
                lv_draw_sw_rgb565_swap(cam_buff, cam_buff_size);
            }

            // Signal display task a new frame is ready
            xSemaphoreGive(frame_sem);

            // Check for capture requests from button
            uint8_t cmd = 0;
            if (xQueueReceive(capture_queue, &cmd, 0) == pdTRUE) {
                if (cmd == 1) {
                    ESP_LOGI("camera_task", "PLAY button pressed. Capture requested.");
                    // TODO: save or process the frame (cam_buff) here
                }
            }
        }
        vTaskDelay(pdMS_TO_TICKS(10));
    }
}

// Display task implementation
static void display_task(void *arg) {
    // Create canvas in display task context
    bsp_display_lock(0);
    camera_canvas = lv_canvas_create(lv_scr_act());
    lv_canvas_set_buffer(camera_canvas, cam_buff, BSP_LCD_H_RES, BSP_LCD_V_RES, LV_COLOR_FORMAT_RGB565);
    lv_obj_center(camera_canvas);
    bsp_display_unlock();

    while (1) {
        // Wait for a new frame
        if (xSemaphoreTake(frame_sem, portMAX_DELAY) == pdTRUE) {
            // Update display with the latest cam_buff
            if (xSemaphoreTake(cam_mutex, pdMS_TO_TICKS(100)) == pdTRUE) {
                bsp_display_lock(0);
                lv_obj_invalidate(camera_canvas);
                bsp_display_unlock();
                xSemaphoreGive(cam_mutex);
            }
        }
    }
}

extern "C" void app_main(void)
{
    // Initialize peripherals
    bsp_i2c_init();
    bsp_display_start();
    bsp_display_backlight_on();

    // ADC button setup for PLAY (ADC1_CH0, voltage ≈ 1.98V)
    button_config_t btn_cfg = {0};
    button_adc_config_t adc_cfg = {
        .unit_id = ADC_UNIT_1,
        .adc_channel = 0,         // ADC1_CH0
        .button_index = 1,        // Index for PLAY button
        .min = 1700,              // Minimum mV threshold (adjust as needed)
        .max = 2100,              // Maximum mV threshold (adjust as needed)
    };
    button_handle_t play_btn = NULL;
    esp_err_t ret = iot_button_new_adc_device(&btn_cfg, &adc_cfg, &play_btn);
    if (play_btn == NULL) {
        ESP_LOGE("main", "PLAY button create failed");
    } else {
        iot_button_register_cb(play_btn, BUTTON_PRESS_DOWN, NULL, play_btn_cb, NULL);
    }

    // Camera init
    camera_config_t camera_config = BSP_CAMERA_DEFAULT_CONFIG;
    camera_config.frame_size = FRAMESIZE_240X240;
    camera_config.pixel_format = PIXFORMAT_RGB565;
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE("main", "Camera Init Failed");
        return;
    }
    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, BSP_CAMERA_VFLIP);
    s->set_hmirror(s, BSP_CAMERA_HMIRROR);

    // Allocate shared buffers
    cam_buff_size = BSP_LCD_H_RES * BSP_LCD_V_RES * 2;
    cam_buff = (uint8_t*)heap_caps_malloc(cam_buff_size, MALLOC_CAP_SPIRAM);
    prev_buff = (uint8_t*)heap_caps_malloc(cam_buff_size, MALLOC_CAP_SPIRAM);
    if (!cam_buff || !prev_buff) {
        ESP_LOGE("main", "Failed to allocate camera buffers");
        return;
    }

    // Create synchronization primitives
    cam_mutex = xSemaphoreCreateMutex();
    frame_sem = xSemaphoreCreateBinary();
    capture_queue = xQueueCreate(4, sizeof(uint8_t));
    if (!cam_mutex || !frame_sem || !capture_queue) {
        ESP_LOGE("main", "Failed to create FreeRTOS primitives");
        return;
    }

    // Create tasks
    // Camera task: capture frames and run motion detection
    xTaskCreate(camera_task, "camera_task", 8192, NULL, configMAX_PRIORITIES - 1, NULL);

    // Display task: create LVGL canvas and update UI when signaled
    xTaskCreate(display_task, "display_task", 4096, NULL, tskIDLE_PRIORITY + 1, NULL);

    // Button handling is done via callback which posts to capture_queue. We keep app_main alive.
    // app_main can either return or suspend itself; keep it running lightly.
    while (1) {
        vTaskDelay(pdMS_TO_TICKS(1000));
    }
}