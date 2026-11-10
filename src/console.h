#pragma once
// =============================================================================
//  Serial console: HELP, STATUS, LIMITS, CAL, TRIP, READ ACCEL, READ TEMP.
//  Used from setup() and loop() only. There is no command to reset a trip:
//  that needs the ACK button on the device.
// =============================================================================

void consolePrintHelp();
void consolePoll();        // loop(): read characters without blocking; run a command at each newline
