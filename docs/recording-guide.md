# Recording guide

This is the operator procedure for one take. The goal is a session that the
estimator can actually use: sharp texture, enough translation, a genuine still
start, and a synchronized stop on both recorders.

## Before recording

- Charge the phone and power the P4 board. Use a card with free space and a
  known-good write history.
- Start the P4 first and wait for the two ready beeps. One low boot beep
  followed by silence means boot did not finish.
- Mount the phone rigidly. The camera-to-IMU transform is calibrated for a
  fixed mount; a shifted bracket invalidates it.
- Clean the lens and lock exposure and focus if the app exposes those controls.
- Check the scene for texture and light.

### Scene

- Prefer walls with posters, furniture, edges, and irregular detail.
- Avoid blank walls, glass, mirrors, and large uniform surfaces.
- Keep moving people and screens out of the field of view; a static scene is
  what the estimator expects.
- Light the scene evenly. Avoid direct sun into the lens and deep shadows.
- Avoid flickering sources, especially 120 Hz LED or fluorescent light. If a
  take is otherwise good and shows row banding, use
  `tools/deflicker_rows.py` offline and record that the video was processed.

### Start position

Stand where the first frame has strong foreground and background features.
The estimator initializes from this view. A featureless start is worse than a
featureless middle: it can prevent initialization entirely.

## Starting a take

1. Hold the phone in landscape and brace it against your body or a rig.
2. Press Start in the app.
3. The app sends up to three acoustic start requests. The P4 replies with the
   attempt it heard.
4. Each recorder targets the next 500 ms boundary on its own time base (UTC on
   the phone; UTC on the P4 only when SNTP succeeded) after a four-second
   guard. The app shows when recording begins.
5. Hold still for the first one to two seconds. The estimator needs a
   stationary window to set gravity and the initial gyro bias.
6. Begin the planned motion slowly. Do not jerk the rig at the start.

If the app reports that no reply arrived, the take is aborted. Check the P4
beeps, speaker volume, microphone, and the console diagnostics before retrying.

## The excitation

The estimator is monocular visual-inertial odometry. It needs both rotation and
translation, and it needs the same scene to stay visible.

A good routine:

1. Still start, two seconds.
2. Slow yaw sweep left and right, about 30° each way.
3. Slow roll and pitch tilts, keeping the horizon and features in view.
4. Walk or step sideways and forward, then back. Translation gives scale.
5. Return toward the start view and repeat one sweep.
6. Keep the motion smooth; avoid fast whips, sudden stops, and shaking.

Useful patterns:

- Orbit: walk a shallow arc around a textured object, keeping it centered.
- Revisit: move out and return along a similar path; loop closure helps the
  estimator and the benchmark.
- Tilt-and-translate: combine a gentle rotation with a step; pure rotation
  gives no scale information.

Avoid:

- pointing at a blank wall or the floor for more than a moment;
- covering the lens or passing a hand in front of it;
- rapid panning that blurs every frame;
- standing in one place and only rotating for the whole take;
- reflective screens and moving crowds.

A take of one to three minutes with varied motion is usually more useful than a
longer take of repetitive rotation.

## Stopping

1. Slow the motion and hold the final view for a moment.
2. Press Stop once.
3. Keep the rig still until the app confirms the take is finished and the P4
   echoes the stop request.
4. Wait for the P4 to finalize and reset. The board reboots after a session;
   wait for its ready beeps before starting the next take.

Do not remove power or the SD card while the session is finalizing. Three low
tones from the P4 mean a write failure forced an early stop; the session should
be treated as suspect.

## After the take

- Pull the phone half from the app-specific external files directory.
- If the two recorders wrote separate directories, score the pair with
  `p4slam-pair` and combine them with `p4slam-merge`.
- Run the pipeline far enough to see the clock fit and QA report before
  spending time on VIO.
- Read `acceptance.json` before using the GT. A rejected GT is moved to
  `gt_orientation.rejected.csv`; do not rename it back into use.

## Quick checklist

| Phase | Check |
|---|---|
| Preflight | P4 ready beeps, card space, lens clean, mount rigid |
| Scene | texture, even light, no flicker, no moving objects |
| Start | still for two seconds, recording confirmed |
| Motion | rotation plus translation, smooth, scene in view |
| Stop | press once, hold still, wait for P4 reset |
| Post | pair, clock stage, QA; read acceptance after the VIO run |
