// Dogistics 2026-11-30: reconstruction of Hiwonder image_transmission_web (no source was shipped, only the binary).
// Evidence from the factory binary / live camera: project "image_transmission_web", esp-who e356eee, IDF v5.0.6,
// AP+STA (AP "HW_ESP32S3CAM" open, STA "HiwonderESP"), board ESP-S3-EYE, /status pixformat 0 (RGB565) framesize 5
// (QVGA), mDNS "ESP-S3-EYE-UNKNOWN-xxxxxx", endpoints /stream (81) /capture /status /mdns /xclk.
// Same structure as esp-who examples/human_face_detection/web without the AI stage: camera -> queue -> httpd.
// The 2 fps limit lives in the esp-who components (patches/esp-who-e356eee-2fps.patch), not here.
#include "who_camera.h"
#include "app_wifi.h"
#include "app_httpd.hpp"
#include "app_mdns.h"

static QueueHandle_t xQueueHttpFrame = NULL;

extern "C" void app_main()
{
    app_wifi_main();

    xQueueHttpFrame = xQueueCreate(2, sizeof(camera_fb_t *));

    register_camera(PIXFORMAT_RGB565, FRAMESIZE_QVGA, 2, xQueueHttpFrame);
    app_mdns_main();
    register_httpd(xQueueHttpFrame, NULL, true);
}
