# BNCHMRK — Architecture & Context Handoff

## Project Goal
Achieve **sub-0.30 m (1 ft)** positioning accuracy on a **Pixel 9** (dual-frequency L1+L5 / E1+E5a raw GNSS, with **Developer Options → Force full GNSS measurements** enabled) using the **NYSDOT NYSNet RTN** (`rtn.dot.ny.gov:8080/net_msm_vrs`), validated against nearby **NOAA NGS geodetic survey marks**.

## Implemented Architecture (Path 1: Pure-Kotlin Float-RTK EKF)

```text
Pixel 9 Raw GNSS (1 Hz)                     NYSNet NTRIP (rtn.dot.ny.gov:8080/net_msm_vrs)
  └─ GnssCollector.kt                         └─ NtripClient.kt (live UTC $GPGGA every 5s)
       ├─ Location (WGS84/ITRF)                    └─ Rtcm3Framer.kt (strict CRC-24Q)
       ├─ RoverEpochObservations (L1/L5, E1/E5a)        └─ Rtcm3Decoder.kt (1005/1006, MSM4-7, 1019)
       └─ GnssNavigationMessage (GPS L1CA)                         │
                   │                                               ▼
                   ├───────────► EphemerisStore ◄──── BroadcastEphemerisFetcher.kt
                   │             (Ephemeris.kt)       (IGS BKG RINEX 3.05 + NOAA S3 RINEX 2.11)
                   ▼
        FloatRtkPositioningEngine.kt (Double-Differenced Code + Carrier-Phase Float-RTK EKF)
                   │
                   ▼ PositionEstimate (NAD83_2011 when FLOAT_RTK/DGNSS, else WGS84_ITRF fallback)
        GeodeticErrorCalculator.kt (EPSG:10334 Helmert transform when frames differ + antenna offset)
                   │
                   ▼
        MainActivity.kt + SurveyMarkSection.kt (Live ENU error, 60s RMS stats, .jsonl export)
```

## Module Map

| Area | File(s) | Purpose |
| :--- | :--- | :--- |
| **Build & Secrets** | `app/build.gradle.kts`, `gradle/libs.versions.toml`, `local.properties` | Reads `nysnet.*` keys from gitignored `local.properties` into `BuildConfig.NYSNET_*` for **debug builds only** (`release` leaves username/password empty). Note: `app/build.gradle.kt` is an unused leftover file ignored by Gradle. |
| **NTRIP & RTCM3** | `ntrip/NtripClient.kt`, `ntrip/Rtcm3Framer.kt`, `ntrip/Rtcm3Decoder.kt` | Streams NYSNet RTCM3 with live UTC NMEA GGA, CRC-24Q verification, and bit-exact decoding of `1005`/`1006` (base ARP in `NAD 83(2011)`), GPS `1074–1077`, Galileo `1094–1097`, and GPS ephemeris `1019`. |
| **Ephemeris & Raw Rover** | `gnss/Ephemeris.kt`, `data/BroadcastEphemerisFetcher.kt`, `gnss/GnssCollector.kt` | Zero-auth GPS+Galileo orbits from IGS BKG (`BRDC00WRD_R_...`) / NOAA S3 (`brdc...n.gz`), on-device GPS L1CA subframe assembler, Keplerian ECEF+Sagnac orbit evaluator, and Pixel 9 raw L1/L5/E1/E5a pseudorange + ADR carrier-phase reconstruction. |
| **RTK Solver** | `engine/PositioningEngine.kt`, `engine/FloatRtkPositioningEngine.kt` | Within-`(Constellation, Band)` Double-Differenced WLS initialization + Joseph-form EKF with block-correlated DD covariance `R`, geometric light-time compensation for fractional `t_rover != t_base`, cycle-slip reset handling, and `STATIC` / `KINEMATIC` process-noise modes. Outputs natively in `PositionFrame.NAD83_2011`. |
| **Geodesy & Datums** | `gnss/GnssModels.kt`, `gnss/GeodeticErrorCalculator.kt` | Inspects each NGS datasheet's `posDatum` (`NAD 83(2011)`, `NAD 83(1996)`, `NAD 83(1986)`, `WGS84/ITRF`, `NAD 27`). Applies NOAA **EPSG:10334** 14-parameter time-dependent Helmert (`ITRF2020 ↔ NAD 83(2011)`) only when observed frame ≠ datasheet datum (~1.26 m horizontal / ~1.24 m vertical shift in NYC; verified < 5 mm against NOAA `NYBP` CORS `DM4134`). |
| **NOAA Survey Marks** | `data/NgsDatasheetClient.kt`, `data/SurveyMarkStore.kt`, `app/src/main/assets/ngs_marks_nyc_27km.json` | Offline catalog of **2,038** recovered NGS marks (excluding `"NOT FOUND"`, any recovery age) within **27 km of the Empire State Building** (`40.74844, -73.98566`), plus live quadtree NOAA refresh and PID lookup. |
| **UI** | `MainActivity.kt`, `ui/SurveyMarkSection.kt` | Float-RTK solver telemetry & mode controls, searchable nearby mark picker (`Good Only` / `Adjusted` / `GNSS 3D` filters), antenna offset inputs (`N`/`E`/`Up`), NOAA datasheet launcher, live ENU error & 60s session `.jsonl` export. |
| **Unit Tests** | `test/.../GeodeticAndNgsTest.kt`, `test/.../FloatRtkSolverTest.kt` | 14 unit tests verifying `NYBP` datum transform, datum classification, recovery filter, CRC-24Q, RTCM 1005 & MSM4 decode, RINEX 3.05 nav parsing, sub-millimeter zero-noise EKF closure, and ~16 cm 60s convergence under smartphone noise + cycle slip. |

## Local Dev Credentials Setup (`local.properties`, gitignored)
```properties
nysnet.host=rtn.dot.ny.gov
nysnet.port=8080
nysnet.mountpoint=net_msm_vrs
nysnet.username=<your-nysnet-username>
nysnet.password=<your-nysnet-password>
```
Run **Gradle Sync** in Android Studio after modifying `local.properties` or `app/build.gradle.kts`.

## Potential Next Steps (Post-Field-Test)
- Inspect live field `.jsonl` logs from Pixel 9 on `net_msm_vrs` to tune code/phase weighting, cycle-slip thresholds, and multipath rejection.
- Add GLONASS (`1084–1087`) or BeiDou (`1124–1127`) support if NYSNet streams them and more sky geometry is needed in urban areas.
- If sub-0.10 m integer-fixed RTK is desired later, consider **Path 2**: embedding RTKLIB `demo5` via Android NDK/JNI behind the existing `PositioningEngine` interface.
