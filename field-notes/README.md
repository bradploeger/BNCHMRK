# Field notes

Raw recordings, photos and fieldbook pages from my tests of BNCHMRK at survey monuments in Queens, New York. I put them here so that anyone can check my results, or find what I missed.

Every file came from a stock Google Pixel 9. Nothing here is simulated.

| Session | Where | What I did |
|---|---|---|
| `2026-12-31-2146-q1` | Monument 26741-2018 | One-minute fixes, standing near the phone |
| `2026-12-31-2351-q1` | Same | One-minute fixes, standing about 20 feet back, phone 10 cm up |
| `2027-01-01-0001-q1` | Same | One-minute fixes, standing about 20 feet back, phone 1 m up |
| `2027-01-01-1131-q5` | A second monument | 16 turns of the phone |
| `2027-01-01-1438-q1` | Monument 26741-2018 | Six minutes back, six over the phone, six back, then 16 turns |
| `2027-01-01-1528-b348` | NGS mark B 348 (KU1054) | Two one-minute fixes and a pressure comparison |
| `2027-01-01-2134-q1` | Monument 26741-2018 | Six minutes back, six over the phone, six back, for satellite G20 |

Times are Eastern.

## What's in each folder

- `gnss_raw.txt.xz`: every satellite measurement Android reported
- `base.rtcm3`: the NYSNet corrections the phone received at that moment
- `imu.csv.xz`: motion sensors and barometer
- `path_live.csv.xz`: the app's own position, second by second
- `stations.jsonl`, `rotations.jsonl`, `procedure.jsonl`: when each step began and ended
- `ORIGINALS.sha256`: fingerprints of the full, uncut recordings

`SHA256SUMS` lists a fingerprint for every file here.

## What I cut, and why

I trimmed each recording to my time at the mark, because some kept running while I walked away. I changed nothing inside the part I kept. I hold the full recordings, and the fingerprints in `ORIGINALS.sha256` will show whether anyone alters them later. I also cropped the photos.

## The January 1 test: did I cause the wobble?

I fixed these rules at 1:08 PM, before the 2:38 PM run.

"Wobble" is how much a satellite's L5 distance error swings from one 20-second block to the next. More than 1.5 m counts as wobbling. Less than 1.0 m counts as calm. A step counts only if the other strong satellites' median wobble stays below 1.0 m.

| Stay back | Stand over | Stay back | Verdict |
|---|---|---|---|
| Calm | Wobbling | Calm | I caused it |
| Wobbling | Wobbling | Wobbling | Something fixed, or steady traffic |
| Calm | Calm | Calm | Not me, this time |

Result for Galileo E34: 0.55 m, 0.53 m, 0.64 m. Calm, calm, calm.

Two things a careful reader should know:

1. In the first step, the other satellites' median came to 1.02 m, just over my own limit.
2. After the run, I found a bug. My script used one reference position for the whole session, and the network moved it when I walked to the second mark. `who_locked.py` holds the rules as I fixed them, and `who_fixed.py` corrects the bug. On the full recording, the locked script gave 0.53 m, 0.54 m and 0.71 m, and the verdict did not change. The trimmed copy here ends before the reference moved, so the two scripts nearly agree on it.

To run it yourself:

```
pip install numpy sgp4
xz -dk 2027-01-01-1438-q1/*.xz
cd analysis
python3 who_fixed.py ../2027-01-01-1438-q1
```

## Known problems

- In `2027-01-01-1528-b348`, the app recorded the wrong mark name and an antenna height of 1 m. The true height, from the disk to the top edge of the phone, was 37.5 inches.
- A kid on a scooter knocked the phone over at 2:57:56 PM on January 1. I stood it back up, and the app repeated that reading.
- In `2027-01-01-1438-q1`, my fieldbook says X+ points to the corner of a building. I aimed it along the red line instead, at about 52° true.
- In `2027-01-01-1438-q1`, the app missed my stop at 225° in the second set of turns, when I turned the whole stand, so I continued to 270°. The fifth position in that set is 270°, not 225°. Android's motion sensor had reported only 2° of a 28° turn.
- I wrote my predictions in a chat with Claude, Anthropic's AI, which also wrote the analysis scripts. No independent party stamped the time.

NYSNet, the New York State DOT network, supplied the corrections. It neither runs nor endorses this project.

## Predictions

`predictions/` holds what I expected before each run, posted before I went out. The first one covers the evening of January 1, 2027. Its result sits at the bottom of the same file, along with a mistake I found afterward.
