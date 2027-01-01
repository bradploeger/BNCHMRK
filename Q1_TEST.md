# Rover Q1 Test

A test build for a tripod over Queens monument 26741-2018. It installs beside Rover Capture as its own app.

It runs two solvers on the same data:

- **New:** carrier clock aligned to the code clock, and a satellite vote. Small juries of satellites, favoring high and strong ones, each
  work out a position, and the one the trusted satellites agree with wins. Satellites that lose the vote count for less. The weights
  fitted to the 2026-12-31 walk now apply only while walking.
- **Original:** the solver exactly as Rover Capture has it.

## Build

In Android Studio: Gradle Sync, then Build > Select Build Variant > `q1test`, then Run.

## At the monument

1. Set the tripod over the center of the mark. Measure from the top of the monument straight up to the phone.
2. Connect Live RTK on the main screen and wait for FLOAT_RTK.
3. Open Photo Capture and leave RAW off. Enter the height under "Mark up to phone, meters", then Start Session.
4. Run seven stations without touching the tripod: Start station, wait for the 60-second result, Leave, repeat. Both solvers start fresh
   each time and see identical data, so this is the fair comparison. Seven matches the 30 December visits.
5. Start one more station for the photos.
6. Take 15 to 20 photos of the building, turning the phone on the tripod and overlapping each shot by about two thirds.
   Include walls that the 1:55 PM walk covered, and keep corners in frame.
7. Leave the station. With the session still running, take 10 to 15 more while walking a few paces toward the building. These tie the
   tripod view to the walking photos.
8. Stand still for 30 seconds, then Stop.
9. Copy the whole session folder to the PC, `gnss_raw.txt` and `base.rtcm3` included.

## The numbers to beat

Three earlier visits to this mark, 19 samples, with the original solver (horizontal spread is about each visit's own mean):

| Visit | Samples | Satellites | Horizontal spread | Height spread |
|---|---|---|---|---|
| 29 Dec, 6:15 PM | 5 x 30 s | 12 | 1.92 m | 2.6 m |
| 30 Dec, 9:41 AM | 7 x 60 s | 15 | 0.88 m | 3.0 m |
| 30 Dec, 11:49 AM | 7 x 60 s | 5 | 5.26 m | 16.9 m |

Those had the phone 0.10 m above the mark. A tripod changes what it can see and what it reflects off, so judge the new solver against the
original on the same stations first, and against this table second.

## Replay of the raw logs, before the next field test

Overlapping 30-second pieces of four one-minute tripod stops on 2026-12-31, horizontal spread / height spread in meters:

| Stop | Original | New |
|---|---|---|
| This monument, 8:31 PM | 3.27 / 6.8 | 0.33 / 1.0 |
| Dusk S1 | 3.02 / 6.6 | 0.64 / 1.6 |
| Dusk S2 | 3.38 / 5.5 | 0.55 / 1.1 |
| Dusk S3 | 3.43 / 3.4 | 0.69 / 1.4 |

These stops were used to design it, and spread is not accuracy. Separate visits are the real test.

## What it can and can't show

- The two solvers' spread, against each other and against earlier visits: yes.
- Which is closer to the truth: only with the official position. Enter it on the capture screen in NAD 83(2011), as degrees or as
  New York Long Island grid feet. Borough records may use an older datum, so ask which one.
- The Doppler check against reflections needs movement, so it does nothing on the tripod. The vote and the clock fix still apply.

## Undo

Stop building the `q1test` variant. Rover Capture's own build is unchanged by this.
