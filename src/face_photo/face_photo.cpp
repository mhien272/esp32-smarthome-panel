
#include "face_photo.h"

#include <Arduino.h>
#include <WiFi.h>
#include <HTTPClient.h>
#include <LovyanGFX.hpp>

#include <freertos/FreeRTOS.h>
#include <freertos/task.h>
#include <freertos/queue.h>

namespace facephoto {

namespace {

// ===================== Configuration =====================

constexpr const char* PHOTO_URL =
    "http://172.20.10.3:8000/Hien_latest.jpg";

constexpr size_t MAX_JPEG_SIZE = 100 * 1024;

constexpr uint32_t HTTP_TIMEOUT_MS = 3000;

// ===================== FreeRTOS queues =====================

QueueHandle_t g_faceRequestQ = nullptr;
QueueHandle_t g_faceResultQ = nullptr;

// ===================== Download and decode =====================

uint16_t* downloadFacePhoto() {
    if (WiFi.status() != WL_CONNECTED) {
        Serial.println("[FACE PHOTO] Wi-Fi not connected");
        return nullptr;
    }

    WiFiClient client;
    HTTPClient http;

    http.setConnectTimeout(HTTP_TIMEOUT_MS);
    http.setTimeout(HTTP_TIMEOUT_MS);

    if (!http.begin(client, PHOTO_URL)) {
        Serial.println("[FACE PHOTO] HTTP begin failed");
        return nullptr;
    }

    int code = http.GET();
    int size = http.getSize();

    Serial.printf("[FACE PHOTO] HTTP: %d\n", code);

    if (code != HTTP_CODE_OK ||
        size <= 0 ||
        static_cast<size_t>(size) > MAX_JPEG_SIZE) {

        Serial.println("[FACE PHOTO] Invalid HTTP response");

        http.end();
        return nullptr;
    }

    Serial.printf(
        "[FACE PHOTO] JPEG size: %d bytes\n",
        size
    );

    // Cap phat buffer JPEG trong PSRAM
    uint8_t* jpeg = static_cast<uint8_t*>(
        ps_malloc(size)
    );

    if (!jpeg) {
        Serial.println("[FACE PHOTO] JPEG allocation failed");

        http.end();
        return nullptr;
    }

    WiFiClient* stream = http.getStreamPtr();

    size_t received = stream->readBytes(
        jpeg,
        size
    );

    http.end();

    Serial.printf(
        "[FACE PHOTO] Received: %u / %d bytes\n",
        static_cast<unsigned int>(received),
        size
    );

    // Kiem tra tinh toan ven co ban cua JPEG
    if (received != static_cast<size_t>(size) ||
        received < 4 ||
        jpeg[0] != 0xFF ||
        jpeg[1] != 0xD8 ||
        jpeg[received - 2] != 0xFF ||
        jpeg[received - 1] != 0xD9) {

        Serial.println("[FACE PHOTO] Invalid JPEG");

        free(jpeg);
        return nullptr;
    }

    // Giai ma JPEG bang LovyanGFX
    LGFX_Sprite spr;

    spr.setPsram(true);
    spr.setColorDepth(16);

    constexpr uint32_t pixelCount =
        WIDTH * HEIGHT;

    if (!spr.createSprite(WIDTH, HEIGHT)) {
        Serial.println("[FACE PHOTO] Sprite allocation failed");

        free(jpeg);
        return nullptr;
    }

    spr.fillScreen(TFT_BLACK);

    uint32_t start = millis();

    bool decoded = spr.drawJpg(
        jpeg,
        received,
        0,
        0
    );

    // Khong con can buffer JPEG
    free(jpeg);

    uint16_t* pixels = nullptr;

    if (decoded) {
        // Buffer RGB565 se duoc chuyen sang UI task
        pixels = static_cast<uint16_t*>(
            ps_malloc(
                pixelCount * sizeof(uint16_t)
            )
        );

        if (pixels) {
            uint16_t* src =
                static_cast<uint16_t*>(spr.getBuffer());

            // Chuyen byte order LovyanGFX sang LVGL
            for (uint32_t i = 0; i < pixelCount; i++) {
                pixels[i] = __builtin_bswap16(src[i]);
            }

            Serial.println("[FACE PHOTO] RGB565 ready");

            Serial.printf(
                "[FACE PHOTO] RGB565 size: %u bytes\n",
                static_cast<unsigned int>(
                    pixelCount * sizeof(uint16_t)
                )
            );

            Serial.printf(
                "[FACE PHOTO] Decode time: %lu ms\n",
                static_cast<unsigned long>(
                    millis() - start
                )
            );
        } else {
            Serial.println(
                "[FACE PHOTO] RGB565 allocation failed"
            );
        }
    } else {
        Serial.println("[FACE PHOTO] JPEG decode failed");
    }

    spr.deleteSprite();

    return pixels;
}

// ===================== Background task =====================

void facePhotoTask(void*) {
    for (;;) {
        uint32_t requestId;

        if (xQueueReceive(
                g_faceRequestQ,
                &requestId,
                portMAX_DELAY
            ) == pdTRUE) {

            Result result{};

            result.requestId = requestId;
            result.pixels = downloadFacePhoto();

            if (xQueueSend(
                    g_faceResultQ,
                    &result,
                    portMAX_DELAY
                ) != pdTRUE) {

                free(result.pixels);
            }
        }
    }
}

} // anonymous namespace

// ===================== Public API =====================

bool begin() {
    // Tranh khoi tao nhieu lan
    if (g_faceRequestQ && g_faceResultQ) {
        return true;
    }

    g_faceRequestQ = xQueueCreate(
        1,
        sizeof(uint32_t)
    );

    g_faceResultQ = xQueueCreate(
        1,
        sizeof(Result)
    );

    if (!g_faceRequestQ || !g_faceResultQ) {
        if (g_faceRequestQ) {
            vQueueDelete(g_faceRequestQ);
        }

        if (g_faceResultQ) {
            vQueueDelete(g_faceResultQ);
        }

        g_faceRequestQ = nullptr;
        g_faceResultQ = nullptr;

        Serial.println("[FACE PHOTO] Queue creation failed");

        return false;
    }

    BaseType_t created = xTaskCreatePinnedToCore(
        facePhotoTask,
        "face_photo",
        8 * 1024,
        nullptr,
        1,
        nullptr,
        0
    );

    if (created != pdPASS) {
        vQueueDelete(g_faceRequestQ);
        vQueueDelete(g_faceResultQ);

        g_faceRequestQ = nullptr;
        g_faceResultQ = nullptr;

        Serial.println("[FACE PHOTO] Task creation failed");

        return false;
    }

    Serial.println("[FACE PHOTO] Initialized successfully");

    return true;
}

bool request(uint32_t requestId) {
    if (!g_faceRequestQ) {
        return false;
    }

    return xQueueSend(
        g_faceRequestQ,
        &requestId,
        0
    ) == pdTRUE;
}

bool poll(Result& result) {
    if (!g_faceResultQ) {
        return false;
    }

    return xQueueReceive(
        g_faceResultQ,
        &result,
        0
    ) == pdTRUE;
}

// ===================== Serial diagnostic =====================

void testHttp() {
    Serial.println("[FACE HTTP] Testing image download...");

    uint16_t* pixels = downloadFacePhoto();

    if (pixels) {
        Serial.println("[FACE HTTP] JPEG download OK");
        Serial.println("[FACE JPEG] Decode OK");

        free(pixels);
    } else {
        Serial.println("[FACE HTTP] Test failed");
    }
}

} // namespace facephoto
