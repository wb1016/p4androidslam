#pragma once

#include <atomic>
#include <cstdint>

// Two-tone Morse command grammar and message decoder. This header and its
// implementation are free of ESP-IDF dependencies so the complete state
// machine can be tested on a host with synthetic blocks.

namespace morse {

constexpr int kFs = 48000;
constexpr int kBlockSamples = 240;
constexpr int kBin3k = 15;
constexpr int kBin6k = 30;

constexpr float kToneHi = 800.0f;
constexpr float kToneLo = 100.0f;
constexpr float kRatioDb = 6.0f;
constexpr float kEdgeGain = 2.0f;

constexpr int kElementBlocks = 16;
constexpr int kVoteFirst = 2;
constexpr int kVoteLast = 13;
constexpr int kMinValidVotes = 8;
constexpr int kMaxNoiseBlocks = 8;
constexpr int kMinGapBlocks = 4;
constexpr int kGapWindowBlocks = 24;
constexpr int kMaxElements = 3;
constexpr int kRepeatLoBlocks = 60;
constexpr int kRepeatHiBlocks = 110;

constexpr int64_t kElementNs = 80LL * 1000 * 1000;
constexpr int64_t kElementGapNs = 60LL * 1000 * 1000;
constexpr int64_t kRepeatGapNs = 500LL * 1000 * 1000;
constexpr int64_t kTurnaroundQuietNs = 500LL * 1000 * 1000;
constexpr int64_t kTurnaroundMaxWaitNs = 1000LL * 1000 * 1000;
constexpr int64_t kReverbMuteNs = 300LL * 1000 * 1000;

enum class Kind : uint8_t { Start, End };
enum class Sym : uint8_t { Dot, Dash };  // dot = 6 kHz, dash = 3 kHz
enum class Block : uint8_t { Quiet, Indeterminate, Tone3k, Tone6k, Noise };

struct Command {
    Kind kind = Kind::Start;
    uint8_t attempt = 1;

    bool operator==(const Command& other) const {
        return kind == other.kind && attempt == other.attempt;
    }
    bool operator!=(const Command& other) const { return !(*this == other); }

    static Command start(uint8_t attempt) { return {Kind::Start, attempt}; }
    static Command end(uint8_t attempt) { return {Kind::End, attempt}; }
};

struct Event {
    Command cmd;
    int64_t onset_ns = 0;
};

struct Stats {
    uint32_t blocks = 0;
    uint32_t blocks_muted = 0;
    uint32_t elements = 0;
    uint32_t letters = 0;
    uint32_t messages = 0;
    uint32_t abort_votes = 0;
    uint32_t abort_noise = 0;
    uint32_t abort_symbols = 0;
    uint32_t abort_letter = 0;
    uint32_t abort_unconfirmed = 0;
    uint32_t abort_mismatch = 0;
    uint32_t edges = 0;
    float peak_amp = 0.0f;
};

float goertzelAmp(const int16_t* samples, int count, int bin);
Block classify(const int16_t* samples, int count, float low, float high,
               float* amplitude_out);
bool decodeLetter(const Sym* symbols, int count, Command* out);
int encodeLetter(Command command, Sym* out);
int messageMs(Command command);
int64_t turnaroundWaitNs(int64_t last_tone_ns, int64_t now_ns);

class Decoder {
public:
    void stepBlock(const int16_t* samples, int64_t block_ns);
    void step(Block block, float amplitude, int64_t block_ns);
    bool poll(Event* out);

    void resetMessage();
    void resetSession();

    void muteUntil(int64_t ns);
    void armResetAfterMute();
    int64_t muteUntilNs() const { return mute_until_ns_.load(); }
    int64_t lastToneNs() const { return last_tone_ns_.load(); }

    const Stats& stats() const { return stats_; }
    bool idle() const { return state_ == State::Idle; }

private:
    enum class State : uint8_t { Idle, Element, GapSearch, WaitRepeat };

    bool isEdge(Block block, float amplitude) const;
    void startElement(Block block, int64_t block_ns, bool new_letter,
                      bool new_message);
    void finishElement();
    void finishLetter();
    void enqueue(const Command& command, int64_t onset_ns);

    State state_ = State::Idle;
    int element_blocks_ = 0;
    int votes_3k_ = 0;
    int votes_6k_ = 0;
    int noise_blocks_ = 0;
    int gap_blocks_ = 0;
    int gap_window_left_ = 0;
    float gap_floor_ = 1e9f;
    Sym symbols_[kMaxElements] = {};
    int symbol_count_ = 0;
    bool have_first_ = false;
    Command first_command_{};
    int64_t first_onset_ns_ = 0;
    int repeat_window_left_ = 0;

    std::atomic<int64_t> mute_until_ns_{0};
    std::atomic<int64_t> last_tone_ns_{0};
    std::atomic<bool> reset_pending_{false};

    static constexpr int kEventQueue = 4;
    Event events_[kEventQueue] = {};
    int event_head_ = 0;
    int event_count_ = 0;
    Stats stats_;
};

}  // namespace morse
