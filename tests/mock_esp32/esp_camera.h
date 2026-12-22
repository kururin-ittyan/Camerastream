// esp_camera.h モック (ホスト構文確認用。実ドライバではない)
// CamerastreamEsp32Dvp.h が使う最小の型・関数だけを再現する。
#ifndef MOCK_ESP_CAMERA_H
#define MOCK_ESP_CAMERA_H

#include <stddef.h>
#include <stdint.h>

typedef enum {
    PIXFORMAT_RGB565,
    PIXFORMAT_YUV422,
    PIXFORMAT_GRAYSCALE,
    PIXFORMAT_JPEG,
    PIXFORMAT_RAW
} pixformat_t;

typedef struct {
    uint8_t *buf;
    size_t len;
    size_t width;
    size_t height;
    pixformat_t format;
} camera_fb_t;

#ifdef __cplusplus
extern "C" {
#endif
camera_fb_t *esp_camera_fb_get(void);
void esp_camera_fb_return(camera_fb_t *fb);
#ifdef __cplusplus
}
#endif

#endif
