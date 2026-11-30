#include "morse_decoder.h"

#include <cmath>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace morse {

float goertzelAmp(const int16_t* samples, int count, int bin) {
    const float coefficient =
        2.0f * std::cos(2.0f * static_cast<float>(M_PI) *
                       static_cast<float>(bin) / static_cast<float>(count));
    float s1 = 0.0f;
    float s2 = 0.0f;
    for (int i = 0; i < count; ++i) {
        const float s0 = static_cast<float>(samples[i]) + coefficient * s1 - s2;
        s2 = s1;
        s1 = s0;
    }
    const float power = s1 * s1 + s2 * s2 - coefficient * s1 * s2;
    return power > 0.0f
               ? 2.0f * std::sqrt(power) / static_cast<float>(count)
               : 0.0f;
}

Block classify(const int16_t* samples, int count, float low, float high,
               float* amplitude_out) {
    const float amp_3k = goertzelAmp(samples, count, kBin3k);
    const float amp_6k = goertzelAmp(samples, count, kBin6k);
    const float maximum = std::fmax(amp_3k, amp_6k);
    const float minimum = std::fmin(amp_3k, amp_6k);
    if (amplitude_out) *amplitude_out = maximum;
    if (maximum < low) return Block::Quiet;
    if (maximum <= high) return Block::Indeterminate;
    if (minimum > 0.0f && 20.0f * std::log10(maximum / minimum) < kRatioDb) {
        return Block::Noise;
    }
    return amp_6k >= amp_3k ? Block::Tone6k : Block::Tone3k;
}

bool decodeLetter(const Sym* symbols, int count, Command* out) {
    if (!symbols || !out || count <= 0) return false;
    if (count == 1) {
        if (symbols[0] == Sym::Dot) {
            *out = Command::end(1);  // E
            return true;
        }
        return false;
    }
    if (count == 2) {
        if (symbols[0] == Sym::Dash && symbols[1] == Sym::Dot) {
            *out = Command::end(2);  // N
            return true;
        }
        return false;
    }
    if (count == 3) {
        const bool dot0 = symbols[0] == Sym::Dot;
        const bool dot1 = symbols[1] == Sym::Dot;
        const bool dash0 = symbols[0] == Sym::Dash;
        const bool dash1 = symbols[1] == Sym::Dash;
        if (dot0 && dot1 && symbols[2] == Sym::Dot) {
            *out = Command::start(1);  // S
            return true;
        }
        if (dot0 && dot1 && symbols[2] == Sym::Dash) {
            *out = Command::start(2);  // U
            return true;
        }
        if (dash0 && dash1 && symbols[2] == Sym::Dash) {
            *out = Command::start(3);  // O
            return true;
        }
        if (dash0 && dash1 && symbols[2] == Sym::Dot) {
            *out = Command::end(3);  // G
            return true;
        }
    }
    return false;
}

int encodeLetter(Command command, Sym* out) {
    const bool start = command.kind == Kind::Start;
    const uint8_t attempt =
        command.attempt >= 1 && command.attempt <= 3 ? command.attempt : 1;
    if (!start && attempt == 1) {
        out[0] = Sym::Dot;
        return 1;
    }
    if (attempt == 1) {
        out[0] = Sym::Dot;
        out[1] = Sym::Dot;
        out[2] = Sym::Dot;
        return 3;
    }
    if (attempt == 2) {
        if (start) {
            out[0] = Sym::Dot;
            out[1] = Sym::Dot;
            out[2] = Sym::Dash;
            return 3;
        }
        out[0] = Sym::Dash;
        out[1] = Sym::Dot;
        return 2;
    }
    if (start) {
        out[0] = Sym::Dash;
        out[1] = Sym::Dash;
        out[2] = Sym::Dash;
        return 3;
    }
    out[0] = Sym::Dash;
    out[1] = Sym::Dash;
    out[2] = Sym::Dot;
    return 3;
}

int messageMs(Command command) {
    Sym symbols[kMaxElements];
    const int count = encodeLetter(command, symbols);
    const int64_t letter_ns =
        count * (kElementNs + kElementGapNs) - kElementGapNs;
    return static_cast<int>((2 * letter_ns + kRepeatGapNs) / 1'000'000LL);
}

int64_t turnaroundWaitNs(int64_t last_tone_ns, int64_t now_ns) {
    if (last_tone_ns <= 0) return 0;
    const int64_t wait = last_tone_ns + kTurnaroundQuietNs - now_ns;
    if (wait <= 0) return 0;
    return wait > kTurnaroundMaxWaitNs ? kTurnaroundMaxWaitNs : wait;
}

void Decoder::stepBlock(const int16_t* samples, int64_t block_ns) {
    float amplitude = 0.0f;
    const Block block = classify(samples, kBlockSamples, kToneLo, kToneHi,
                                 &amplitude);
    step(block, amplitude, block_ns);
}

void Decoder::muteUntil(int64_t ns) {
    int64_t current = mute_until_ns_.load(std::memory_order_relaxed);
    while (ns > current &&
           !mute_until_ns_.compare_exchange_weak(current, ns)) {
    }
}

void Decoder::armResetAfterMute() {
    reset_pending_.store(true, std::memory_order_release);
}

bool Decoder::poll(Event* out) {
    if (!out || event_count_ == 0) return false;
    *out = events_[event_head_];
    event_head_ = (event_head_ + 1) % kEventQueue;
    --event_count_;
    return true;
}

void Decoder::resetMessage() {
    state_ = State::Idle;
    element_blocks_ = 0;
    votes_3k_ = 0;
    votes_6k_ = 0;
    noise_blocks_ = 0;
    symbol_count_ = 0;
    have_first_ = false;
    first_onset_ns_ = 0;
    repeat_window_left_ = 0;
    gap_blocks_ = 0;
    gap_window_left_ = 0;
    gap_floor_ = 1e9f;
}

void Decoder::resetSession() {
    resetMessage();
    event_head_ = 0;
    event_count_ = 0;
}

void Decoder::enqueue(const Command& command, int64_t onset_ns) {
    if (event_count_ >= kEventQueue) return;
    events_[(event_head_ + event_count_) % kEventQueue] = Event{command, onset_ns};
    ++event_count_;
    ++stats_.messages;
}

bool Decoder::isEdge(Block block, float amplitude) const {
    if (block != Block::Tone3k && block != Block::Tone6k) return false;
    if (gap_blocks_ < kMinGapBlocks) return false;
    return amplitude > kEdgeGain * std::fmax(gap_floor_, kToneLo);
}

void Decoder::startElement(Block block, int64_t block_ns, bool new_letter,
                           bool new_message) {
    if (new_letter) symbol_count_ = 0;
    if (new_message) first_onset_ns_ = block_ns;
    votes_3k_ = 0;
    votes_6k_ = 0;
    noise_blocks_ = 0;
    element_blocks_ = 0;
    state_ = State::Element;
    if (block == Block::Tone6k) {
        ++votes_6k_;
    } else {
        ++votes_3k_;
    }
    ++stats_.edges;
}

void Decoder::finishElement() {
    const int valid_votes = votes_3k_ + votes_6k_;
    if (symbol_count_ >= kMaxElements) {
        ++stats_.abort_symbols;
        resetMessage();
        return;
    }
    if (valid_votes < kMinValidVotes) {
        ++stats_.abort_votes;
        resetMessage();
        return;
    }
    if (noise_blocks_ > kMaxNoiseBlocks) {
        ++stats_.abort_noise;
        resetMessage();
        return;
    }
    symbols_[symbol_count_++] = votes_6k_ > votes_3k_ ? Sym::Dot : Sym::Dash;
    ++stats_.elements;
    state_ = State::GapSearch;
    gap_window_left_ = kGapWindowBlocks;
    gap_blocks_ = 0;
    gap_floor_ = 1e9f;
}

void Decoder::finishLetter() {
    ++stats_.letters;
    Command command;
    if (!decodeLetter(symbols_, symbol_count_, &command)) {
        ++stats_.abort_letter;
        resetMessage();
        return;
    }
    if (!have_first_) {
        have_first_ = true;
        first_command_ = command;
        repeat_window_left_ = kRepeatHiBlocks;
        state_ = State::WaitRepeat;
        gap_blocks_ = 0;
        gap_floor_ = 1e9f;
        return;
    }
    if (command == first_command_) {
        enqueue(command, first_onset_ns_);
    } else {
        ++stats_.abort_mismatch;
    }
    resetMessage();
}

void Decoder::step(Block block, float amplitude, int64_t block_ns) {
    if (block_ns < mute_until_ns_.load(std::memory_order_acquire)) {
        ++stats_.blocks_muted;
        return;
    }
    if (reset_pending_.exchange(false, std::memory_order_acq_rel)) {
        resetMessage();
    }

    ++stats_.blocks;
    if (amplitude > stats_.peak_amp) stats_.peak_amp = amplitude;
    if (block == Block::Tone3k || block == Block::Tone6k) {
        last_tone_ns_.store(block_ns);
    }

    switch (state_) {
        case State::Idle:
            if (block == Block::Tone3k || block == Block::Tone6k) {
                startElement(block, block_ns, true, true);
            }
            return;

        case State::Element: {
            ++element_blocks_;
            if (element_blocks_ >= kVoteFirst && element_blocks_ <= kVoteLast) {
                if (block == Block::Tone6k) {
                    ++votes_6k_;
                } else if (block == Block::Tone3k) {
                    ++votes_3k_;
                } else if (block == Block::Noise) {
                    ++noise_blocks_;
                }
            }
            if (element_blocks_ >= kElementBlocks) finishElement();
            return;
        }

        case State::GapSearch: {
            ++gap_blocks_;
            if (amplitude < gap_floor_) gap_floor_ = amplitude;
            if (isEdge(block, amplitude)) {
                startElement(block, block_ns, false, false);
                return;
            }
            if (--gap_window_left_ > 0) return;
            finishLetter();
            return;
        }

        case State::WaitRepeat: {
            if (--repeat_window_left_ <= 0) {
                ++stats_.abort_unconfirmed;
                resetMessage();
                return;
            }
            ++gap_blocks_;
            if (amplitude < gap_floor_) gap_floor_ = amplitude;
            if (isEdge(block, amplitude) && gap_blocks_ >= kRepeatLoBlocks) {
                startElement(block, block_ns, true, false);
            }
            return;
        }
    }
}

}  // namespace morse
