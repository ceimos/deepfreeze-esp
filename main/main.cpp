#include <stdio.h>
#include "bsp/esp-bsp.h"
#include "esp_camera.h"
#include "freertos/FreeRTOS.h"
#include "freertos/task.h"
#include "esp_log.h"
#include "lvgl.h"

extern "C" void app_main(void)
{
    // 1. Initialize I2C (required for camera)
    bsp_i2c_init();

    // 2. Initialize LCD display (with LVGL)
    bsp_display_start();
    bsp_display_backlight_on();

    // 3. Initialize camera with default config
    camera_config_t camera_config = BSP_CAMERA_DEFAULT_CONFIG;
    camera_config.frame_size = FRAMESIZE_240X240; // or FRAMESIZE_QQVGA
    camera_config.pixel_format = PIXFORMAT_RGB565; // Match LCD color format
    esp_err_t err = esp_camera_init(&camera_config);
    if (err != ESP_OK) {
        ESP_LOGE("main", "Camera Init Failed");
        return;
    }
    sensor_t *s = esp_camera_sensor_get();
    s->set_vflip(s, BSP_CAMERA_VFLIP);
    s->set_hmirror(s, BSP_CAMERA_HMIRROR);

    // 4. Allocate buffer for LVGL canvas
    uint32_t cam_buff_size = BSP_LCD_H_RES * BSP_LCD_V_RES * 2;
    uint8_t *cam_buff = (uint8_t*)heap_caps_malloc(cam_buff_size, MALLOC_CAP_SPIRAM);

    // 5. Create LVGL canvas
    bsp_display_lock(0);
    lv_obj_t *camera_canvas = lv_canvas_create(lv_scr_act());
    lv_canvas_set_buffer(camera_canvas, cam_buff, BSP_LCD_H_RES, BSP_LCD_V_RES, LV_COLOR_FORMAT_RGB565);
    lv_obj_center(camera_canvas);
    bsp_display_unlock();

    // 6. Main loop: fetch camera frame and display
    while (1) {
        camera_fb_t *pic = esp_camera_fb_get();
        if (pic) {
            bsp_display_lock(0);
            memcpy(cam_buff, pic->buf, cam_buff_size);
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