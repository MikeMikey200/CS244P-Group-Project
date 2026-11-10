#pragma once
// =============================================================================
//  The status screen on the SPI OLED. Used from setup() and loop() only.
//  Everything else keeps working if there is no display.
// =============================================================================

bool oledBegin();                                        // setup(), after the SPI bus
void oledMessage(const char* line1, const char* line2);  // setup(): a short message, e.g. while calibrating
void oledDraw();                                         // loop(), every DISPLAY_MS
