# Tools

Standalone utilities that operate on session files without the firmware,
composer, or Android application. Each script is self-contained and prints its
own `--help`.

| Tool | Purpose |
|---|---|
| `make_checkerboard.py` | Render a printable calibration target |
| `deflicker_rows.py` | Suppress per-row mains flicker in a video |
| `compress_session_videos.py` | Re-encode archive copies above a bitrate budget |
| `synthetic_session.py` | Write a synthetic phone/P4 session for format tests |

## make_checkerboard.py

Renders the default ten-by-seven-square board, which gives nine-by-six inner
corners, as a 1920x1080 PNG:

```bash
python3 tools/make_checkerboard.py --out checkerboard_9x6.png
```

Print it flat, measure the square edge in metres, and pass that value to
`p4-calib --square`. `--cols`, `--rows`, `--width`, `--height`, `--scale`, and
`--margin` control the layout.

## deflicker_rows.py

Normalises per-row mean and contrast against the adjacent frame. It needs
NumPy and `ffmpeg`/`ffprobe` on `PATH`:

```bash
python3 tools/deflicker_rows.py input.mp4 output.mp4
```

`--fps` resamples after normalisation; `--crf` and `--preset` control the
libx264 encode. The tool does not blend frames across time.

## compress_session_videos.py

Scans MP4 files and re-encodes only those above a bitrate threshold. The
default is 35 Mbit/s and a scan of `./sessions`:

```bash
python3 tools/compress_session_videos.py sessions/
```

`--keep-original` writes `<stem>.crf20.mp4` instead of replacing the source;
`--dry-run` lists candidates. The archive recipe forces a 240 fps grid, so run
the visual estimator on the original file whenever frame timestamps matter.
A JSON marker next to the output prevents a second lossy pass.

## synthetic_session.py

Writes a complete synthetic phone/P4 session using only the standard library:

```bash
python3 tools/synthetic_session.py --out /tmp/p4slam-synthetic
```

`--duration`, `--odr`, `--phone-rate`, and `--name` control the content. The
pipeline's `p4slam-synthetic` command is the higher-level generator used by the
analysis tests; this script is the dependency-free format fixture.

## Tests

```bash
python3 -m unittest discover -s tools/tests -v
```

The row-normalisation test uses NumPy and is skipped when it is unavailable.
The format tests read and write the contracts in
[`../docs/dataset-format.md`](../docs/dataset-format.md).
