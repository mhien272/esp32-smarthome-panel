#pragma once

#include <stdint.h>

namespace facephoto {

constexpr uint16_t WIDTH = 240;
constexpr uint16_t HEIGHT = 240;

struct Result {
    uint32_t requestId;
    uint16_t* pixels;
};

// Khoi tao queue va background task
bool begin();

// Gui yeu cau tai anh
bool request(uint32_t requestId);

// Nhan ket qua, khong block UI
bool poll(Result& result);

// Kiem thu HTTP qua Serial
void testHttp();

}