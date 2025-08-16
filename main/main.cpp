#include <stdio.h>
#include "bsp/esp-bsp.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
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
// Play button callback flag
static bool capture_requested = false;

static void play_btn_cb(void *arg, void *usr_data) {
    capture_requested = true;
}

extern "C" void app_main(void)
{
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

    uint32_t cam_buff_size = BSP_LCD_H_RES * BSP_LCD_V_RES * 2;
    uint8_t *cam_buff = (uint8_t*)heap_caps_malloc(cam_buff_size, MALLOC_CAP_SPIRAM);
    uint8_t *prev_buff = (uint8_t*)heap_caps_malloc(cam_buff_size, MALLOC_CAP_SPIRAM);

    bsp_display_lock(0);
    lv_obj_t *camera_canvas = lv_canvas_create(lv_scr_act());
    lv_canvas_set_buffer(camera_canvas, cam_buff, BSP_LCD_H_RES, BSP_LCD_V_RES, LV_COLOR_FORMAT_RGB565);
    lv_obj_center(camera_canvas);
    bsp_display_unlock();

    bool first_frame = true;
    int totalPixels = BSP_LCD_H_RES * BSP_LCD_V_RES;
    int motion_frame_count = 0;
    const int MOTION_FRAME_THRESHOLD = 3;

    while (1) {
        camera_fb_t *pic = esp_camera_fb_get();
        if (pic) {
            bsp_display_lock(0);
            bool motion_detected = false;
            if (!first_frame) {
                motion_detected = detect_motion(pic->buf, prev_buff, cam_buff_size, totalPixels, motion_frame_count, MOTION_FRAME_THRESHOLD);
            } else {
                first_frame = false;
            }

            memcpy(cam_buff, pic->buf, cam_buff_size);
            memcpy(prev_buff, pic->buf, cam_buff_size);

            // Capture frame if play button pressed
            if (capture_requested) {
                ESP_LOGI("main", "PLAY button pressed. Capturing frame...");
                // TODO: Save or process the frame here
                capture_requested = false;
            }

            esp_camera_fb_return(pic);

            if (BSP_LCD_BIGENDIAN) {
                lv_draw_sw_rgb565_swap(cam_buff, cam_buff_size);
            }
            lv_obj_invalidate(camera_canvas);
            bsp_display_unlock();
        }
        vTaskDelay(1);
    }
}