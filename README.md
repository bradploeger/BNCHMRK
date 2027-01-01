# BNCHMRK

**Byzantine Navigation Consensus for High-accuracy Mobile Real-time Kinematics**

*AKA Brad's Navigation Contraption, Held over Monuments, Reasonably Kinematic*

> Teaching a phone to fly on instruments.

BNCHMRK turns a stock Android phone into a survey-style GNSS rover. It reads the raw satellite measurements from a Pixel 9, takes live corrections from a reference network, and computes its own position in pure Kotlin. No external antenna, no extra hardware.

Finding yourself by GPS in a city is like standing in a racquetball court with your eyes closed, trying to work out where you are by ear. Every wall throws back an echo, and every echo makes a sound seem farther away than it is. BNCHMRK fights the echoes by making the satellites vote.

## How it works

1. **Collect.** The phone records raw GPS and Galileo code, carrier phase and Doppler on L1/E1 and L5/E5a once a second.
2. **Correct.** An NTRIP stream supplies RTCM3 corrections. Development uses NYSNet, the New York State DOT network.
3. **Vote.** Small juries of satellites each work out a position, and the one that the trusted satellites agree on wins. High, strong satellites carry more weight. Satellites that lose the vote count for less.
4. **Solve.** A float-RTK Kalman filter combines double-differenced code and carrier phase into a position in NAD 83(2011).

`ARCHITECTURE.md` maps the code.

## Results so far

One night, 31 December 2026: 60-second fixes with the phone 10 cm above a survey monument in Queens, New York. Both solvers ran on the same data.

| Horizontal spread | Original solver | With the vote |
|---|---|---|
| Monument, stations 1–5 | 1.87 m | **0.28 m** |
| Monument, all 6 stations | 1.74 m | 1.55 m |
| Second site, 5 stations | 7.91 m | **0.76 m** |

Read these with care:

- They measure **precision**, how closely fixes agree with each other. Nobody has checked them against the monument's official coordinates yet.
- Station 6 missed by 3.6 m, and we don't know why.
- Height still spreads by about 2 m.

This is an experiment. Do not use it for legal surveys, construction or navigation.

## Status

| Part | State |
|---|---|
| **Navsat:** float RTK with satellite voting | Works in the app |
| **Building:** place the phone by matching photos to a 3D model | Works in offline analysis, not in the app |
| **Celestial:** find true heading from planets and stars in a photo | Shown once, offline, with Jupiter, Castor and Pollux |

The goal is to let all three check one another.

## Get real-time corrections

BNCHMRK needs a live correction stream, sent over the internet by a protocol called NTRIP. A network of fixed receivers works out the errors in the satellite signals, and the stream passes them to your phone.

### In New York: NYSNet

1. Go to the [NYSNet account page](https://cors.dot.ny.gov/SBC/Account/Index) and choose **Create account**.
2. Pick two logins: one for the website and one for NTRIP. BNCHMRK uses the **NTRIP** login. Choose an NTRIP password that you use nowhere else, because BNCHMRK sends it over an unencrypted connection.
3. Confirm your account from the email that NYSNet sends you.
4. Log in, open the **Shops** tab, and subscribe to **Network Connections & RINEX Products (Recommended)**. The single-site subscription does not include the stream that BNCHMRK uses.
5. Wait for the confirmation email. NYSNet staff review requests during office hours, Monday through Friday, 8:30 to 4:30, and a review can take several hours.
6. Enter these settings, either in the app under **NYSNet Settings** or in `local.properties` before you build:

   | Setting | Value |
   |---|---|
   | Host | `rtn.dot.ny.gov` |
   | Port | `8080` |
   | Mountpoint | `net_msm_vrs` |
   | Username and password | Your NTRIP login, which is case-sensitive |

7. Take the phone outdoors, with a clear view of the sky, and tap **Connect Live RTK**.

Subscriptions last one year, and NYSNet emails you before yours expires. Check the [NYSNet site](https://cors.dot.ny.gov/SBC/Account/Index) for current terms, since these steps can change. For account help, write to cors@dot.ny.gov.

### Everywhere else

Many state transportation departments run a similar network. Search for your state's name with "real-time network" or "RTN". Look for a stream that:

- uses RTCM 3 with MSM4, MSM5, MSM6 or MSM7 messages for GPS and Galileo
- includes L5/E5a as well as L1/E1, for the best results
- sends its base position (message 1005 or 1006) in NAD 83(2011), because BNCHMRK labels its results with that datum

Nobody has tested BNCHMRK with a network other than NYSNet.

**Your location:** network streams need to know roughly where you are, so BNCHMRK sends your position to the correction service every few seconds while you stay connected.

## Build it

You need Android Studio, a phone that reports raw carrier phase (tested on a Pixel 9 only), and [real-time corrections](#get-real-time-corrections).

1. Clone the repository and open it in Android Studio.
2. Add your credentials to `local.properties`, which git ignores:

   ```properties
   nysnet.host=rtn.dot.ny.gov
   nysnet.port=8080
   nysnet.mountpoint=net_msm_vrs
   nysnet.username=<your-ntrip-username>
   nysnet.password=<your-ntrip-password>
   ```

3. On the phone, turn on **Developer options > Force full GNSS measurements**.
4. Under **Build > Select Build Variant**, pick one:
   - `debug` installs **Rover Capture**, with the original solver.
   - `q1test` installs **Rover Q1 Test**, which runs the new and original solvers side by side.

**Keep your debug builds private.** Debug and q1test builds contain the credentials from `local.properties`.

`Q1_TEST.md` gives the field procedure.

## How I use AI

I bring the questions, the ideas and the field tests. AI helps me work through the math, and write and check the code.

## Thanks

Thank you to the CORS/NTRIP team at NYSNet, the New York State DOT's reference network. Their corrections help make all of this possible, and they have been remarkably helpful to one crazy software developer.

## Names and affiliation

BNCHMRK is an independent project. NYSDOT does not run, sponsor or endorse it. The code still uses the package name `com.example.nysnetrover`, from before the project had a name.
