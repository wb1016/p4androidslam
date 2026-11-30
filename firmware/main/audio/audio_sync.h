#pragma once

#include <cstdint>

#include "morse_decoder.h"

// Audio transport for the acoustic command link: ES8311 codec, full-duplex
// I2S, and the task that turns microphone blocks into decoded commands.

namespace audio_sync {

using Command = morse::Command;
using Kind = morse::Kind;

struct CommandEvent {
    Command cmd;
    int64_t detected_ns = 0;
    bool confirmed = false;
};

bool init();
void startListen();
bool popCommand(CommandEvent* out);
bool sendCommand(Command command, int64_t* emit_ns_out);
void beep(uint32_t frequency_hz, int duration_ms);
morse::Stats rxStats();
void dumpRxStats(const char* tag);

}  // namespace audio_sync
