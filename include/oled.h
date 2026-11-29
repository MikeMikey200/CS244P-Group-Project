#pragma once

bool oledBegin();                                        // setup(), after the SPI bus
void oledMessage(const char* line1, const char* line2);  // setup(): a short message, e.g. while calibrating
void oledDraw();                                         // loop(), every DISPLAY_MS
