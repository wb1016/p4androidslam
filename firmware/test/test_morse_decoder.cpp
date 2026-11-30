#include <cstdint>
#include <cstdio>
#include <cstdlib>

#include "audio/morse_decoder.h"

namespace {

void expect(bool condition, const char* message) {
    if (!condition) {
        std::printf("FAILED: %s\n", message);
        std::exit(1);
    }
}

struct Feeder {
    morse::Decoder& decoder;
    int64_t now_ns = 5'000'000;
    static constexpr int64_t kStepNs = 5'000'000;

    void feedBlock(morse::Block block, float amplitude) {
        decoder.step(block, amplitude, now_ns);
        now_ns += kStepNs;
    }

    void quiet(int blocks) {
        for (int i = 0; i < blocks; ++i) feedBlock(morse::Block::Quiet, 1.0f);
    }

    void element(morse::Sym symbol) {
        const morse::Block block =
            symbol == morse::Sym::Dot ? morse::Block::Tone6k
                                      : morse::Block::Tone3k;
        // The onset block starts the element; the decoder closes it after
        // kElementBlocks further blocks.
        feedBlock(block, 1000.0f);
        for (int i = 0; i < morse::kElementBlocks; ++i) {
            feedBlock(block, 1000.0f);
        }
    }

    void letter(morse::Command command) {
        morse::Sym symbols[morse::kMaxElements];
        const int count = morse::encodeLetter(command, symbols);
        for (int i = 0; i < count; ++i) {
            element(symbols[i]);
            if (i + 1 < count) quiet(4);
        }
        quiet(morse::kGapWindowBlocks);
    }

    void repeat_gap() { quiet(60); }
};

morse::Command receive(morse::Command first, morse::Command second) {
    morse::Decoder decoder;
    Feeder feed{decoder};
    feed.letter(first);
    feed.repeat_gap();
    feed.letter(second);
    morse::Event event;
    expect(decoder.poll(&event), "expected one decoded message");
    expect(event.cmd == first, "event keeps the anchored attempt");
    return event.cmd;
}

}  // namespace

int main() {
    using morse::Command;
    using morse::Kind;

    const Command commands[] = {
        Command::start(1), Command::start(2), Command::start(3),
        Command::end(1),   Command::end(2),   Command::end(3),
    };
    for (const Command& command : commands) {
        const Command decoded = receive(command, command);
        expect(decoded.kind == command.kind, "kind survives round trip");
        expect(decoded.attempt == command.attempt, "attempt survives round trip");
    }

    expect(morse::messageMs(Command::start(1)) == 1220, "start S duration");
    expect(morse::messageMs(Command::end(1)) == 660, "end E duration");
    expect(morse::messageMs(Command::end(2)) == 940, "end N duration");

    expect(morse::turnaroundWaitNs(0, 1000) == 0, "no inbound tone");
    expect(morse::turnaroundWaitNs(1'000'000'000, 1'000'000'000) ==
               morse::kTurnaroundQuietNs,
           "turn-around waits the quiet interval");
    expect(morse::turnaroundWaitNs(1'000'000'000, 1'600'000'000) == 0,
           "turn-around ends after the interval");
    expect(morse::turnaroundWaitNs(2'000'000'000, 1'000'000'000) ==
               morse::kTurnaroundMaxWaitNs,
           "turn-around is capped");

    {
        morse::Decoder decoder;
        Feeder feed{decoder};
        feed.letter(Command::start(1));
        feed.repeat_gap();
        feed.letter(Command::start(2));
        morse::Event event;
        expect(!decoder.poll(&event), "mismatched repeat produces no event");
        expect(decoder.stats().abort_mismatch == 1, "mismatch is counted");
    }

    {
        morse::Decoder decoder;
        Feeder feed{decoder};
        feed.letter(Command::start(1));
        feed.quiet(morse::kRepeatHiBlocks);
        morse::Event event;
        expect(!decoder.poll(&event), "lone letter produces no event");
        expect(decoder.stats().abort_unconfirmed == 1,
               "lone letter is counted");
    }

    {
        morse::Decoder decoder;
        Feeder feed{decoder};
        feed.letter(Command::start(1));
        feed.repeat_gap();
        feed.letter(Command::start(1));
        expect(decoder.stats().messages == 1, "confirmed message counted");
        expect(decoder.stats().letters == 2, "two letters counted");
        decoder.resetSession();
        morse::Event event;
        expect(!decoder.poll(&event), "session reset clears events");
    }

    std::printf("morse_decoder: ok\n");
    return 0;
}
