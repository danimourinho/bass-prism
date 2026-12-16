# Bass Prism

**Three-band parallel bass distortion for MOD devices** (LV2 plugin)
by HLG Audio Labs · free and open source (MIT licence) · mono and stereo

<p align="center"><img src="docs/bass-prism-face.jpg" alt="Bass Prism pedal face" width="300"></p>

My first plugin, made together with Claude. I wanted a heavy, dirty distortion for djent and progressive metal bass, so I made my own.

Bass Prism splits your bass into three bands (Low, Mid and High), treats each band differently, and blends them back together. The low end stays big, clean and tight. The mids and highs get as much distortion as you want. You get a heavy, modern bass tone without losing the foundation.

## Installation

Choose the recipe that fits your pedalboard. The two plugins can be installed side by side.

| Recipe | When to use it |
|---|---|
| [Bass Prism](bass-prism.mk) | One input and one output for a mono signal chain. |
| [Bass Prism Stereo](bass-prism-stereo.mk) | Two inputs and two outputs for stereo effects, or a single bass feeding two outputs. Both sides share the knobs. |

1. Connect your MOD device over USB, open the [MOD Cloud Builder](https://builder.mod.audio/buildroot) and upload the `.mk` file you chose.
2. The builder compiles Bass Prism for the MOD Dwarf, MOD Duo and MOD Duo X in one go.
3. Install it to your device from the builder, then add **Bass Prism** or **Bass Prism Stereo** to a pedalboard like any other plugin.

Note: the Cloud Builder installs to real MOD devices only, so it doesn't work for MOD Desktop.
If an old version of Bass Prism is already on your device, remove it first so the new one shows up.
After updating from version 1.1 or older, load your pedalboard again once. Your settings are kept.

## Bass Prism Stereo

- **Input Mode** defaults to **Auto**. Connect your bass to **Mono / Left** and you’ll hear it on both outputs. Auto saves CPU by processing one input until the first signal arrives on the right. It then stays in stereo, even during pauses. Choose **Stereo** to keep the inputs separate from the start, or **Mono / Left** to ignore the right input.
- **Comp Mode** defaults to **Dual Mono**, with independent low-band compression on each side. **Stereo Link** applies the same gain reduction to both sides to keep the stereo image steady. **Mono Low** centres only the lows below the Low/Mid split and leaves the mids and highs in stereo.
- **Cab** starts off in the stereo version. Choose a WAV file from **Speaker Cabinets IRs** and turn **Cab** on. A mono IR works on both sides. A stereo IR keeps its left and right channels, even with one bass plugged in. With Cab off or no IR selected, the plugin skips cabinet processing.
- **Mid Boost** is off by default. Assign it to a footswitch to switch between two drive levels without moving the **Mid Drive** knob. For example, set the knob to 30% and step on the switch for 60%. Step again to return to 30%. **Mid Boost Direction** selects +30 or −30 percentage points, limited to 0–100%.

## How it works

- **Low band:** clean, with a strong levelling compressor. Turn it up and the lows get thicker and more even. It also has a built-in low-end boost, so the bottom stays solid even with heavy distortion on top.
- **Mid band:** high-passed, then driven into a smooth clipper. This gives body, growl and bite.
- **High band:** driven harder into the clipper, then softened with a steep low-pass. This gives grit and aggression without harsh fizz.
- The Mid and High bands are processed at double the sample rate, which keeps the distortion smooth and clean.
- An optional speaker cabinet IR (see "The CAB section" below) goes after the bands, on the Mid and High bands by default.
- A soft ceiling on the final output rounds off very loud peaks, so the plugin itself shouldn't hard-clip.

## Controls

| Control | Range | Default | What it does |
|---|---|---|---|
| **Low Comp** | 0–100 % | 50 | Amount of compression on the low band (and the gain that goes with it). 0 is gentle, 100 is heavily squashed. |
| **Low Level** | -48 to 0 dB | -12 | Volume of the low band. |
| **Mid Drive** | 0–100 % | 50 | How hard the mid band is distorted. |
| **Mid Level** | -48 to 0 dB | -12 | Volume of the mid band. |
| **High Drive** | 0–100 % | 50 | How hard the high band is distorted. |
| **High Level** | -48 to 0 dB | -12 | Volume of the high band. |
| **Low/Mid Split** | 70–400 Hz | 200 | Where the low band ends and the mid band starts. |
| **Mid/High Split** | 100–2000 Hz | 800 | Where the mid band ends and the high band starts. |
| **Output** | 0–100 % | 70 | Master volume. 70 % is neutral (no boost or cut). |
| **Feed** | DI / PRE-DRIVEN | DI | The small rocker switch at the bottom left of the pedal. DI is for a clean bass. PRE-DRIVEN is for a signal that is already distorted. See the next section. |
| **Low / Mid / High Mute** | on / off | off | Mutes a whole band (its Level goes to silence). Handy for finding the sound of each band on its own. These are the small round **M** buttons on the pedal face (one above each band), and they are also in the settings screen. |
| **Cab** (ON) | on / off | on (mono), off (stereo) | Turns the cabinet IR on or off. With no IR file loaded it does nothing. |
| **Low thru Cab** (LOW THRU) | on / off | off | Off: only the Mid and High bands go through the cabinet, the Low band stays clean. On: all three bands go through it. |
| **Cab IR** (IR) | a .wav file | none | The speaker cabinet impulse response. |
| **Bypass** | on / off | off | Passes your dry signal straight through. |

On the MOD Dwarf the settings screen groups the controls by band (Low, Mid, High, the two splits, Output, Feed and Cab).

## The CAB section: cabinet IR loader

The CAB section is in the bottom right corner of the pedal.

- **IR:** press it to open the list of the speaker cabinet files (.wav) in your device's **Speaker Cabinets IRs** folder, and pick one. The name of the loaded file is shown under CAB ("no IR loaded" when empty). You can also pick the file from the settings screen (**Cab IR**).
- **ON** (yellow light): turns the cabinet on or off, so you can compare quickly.
- **LOW THRU** (blue light): by default only the Mid and High bands go through the cabinet, so the low end stays clean and tight. Turn it on to send all three bands through the cabinet. It can be a little louder this way, because many cabinets add some bass.

Details:
- The loudness of each cabinet is matched automatically (200 Hz to 5 kHz on average at 0 dB), so changing files does not make the volume jump.
- No added latency. Switching ON or LOW THRU, or changing files while playing, uses a short 10 ms fade, so there are no clicks.
- With no file loaded, or with ON switched off, Bass Prism sounds exactly as it does without the cabinet, sample for sample.
- Most WAV files work: 8, 16, 24 or 32-bit, 32 or 64-bit float, mono or stereo (Bass Prism uses the first channel and Bass Prism Stereo uses both), at any common sample rate (it is converted to your device's rate). The first 2048 samples are used (about 43 ms at 48 kHz), which is plenty for a speaker cabinet.

## The Feed switch: DI or PRE-DRIVEN

This is the little rocker switch at the bottom left of the pedal (DI on the left, PRE-DRIVEN on the right).

- **DI (default):** use it when you plug in a clean bass, or put only clean effects before Bass Prism (compressor, EQ, boost). This is how the plugin is meant to be played.
- **PRE-DRIVEN:** use it when something before Bass Prism already distorts your bass, like a fuzz or drive pedal, or an amp capture. A distorted signal is much hotter and fuller than a clean one, so the Mid and High bands would get pushed too hard and sound harsh and fizzy. PRE-DRIVEN turns the signal going into the Mid and High distortion down by 12 dB, then brings the volume back up afterwards, so the overall level stays about the same.
- The **Low band is not affected** by this switch.

Tip: if your sound is fizzy with a pedal in front, flip to PRE-DRIVEN, then use Mid Drive and High Drive to find the amount of bite you like. Putting Bass Prism first in the chain and a pedal after it usually gives the cleanest result.

## Quick-start tips

1. Start with the defaults, then bring the bands in one at a time by raising each Level.
2. Set the splits to match your bass: a lower Low/Mid split keeps more of the body in the clean low band.
3. Use Low Comp for weight and sustain, and Mid and High Drive for aggression.
4. Use the Mute switches to hear what each band contributes.
5. Load a cabinet IR and flip ON to compare. Keep LOW THRU off for the tightest low end.

## Compatibility

Made for **MOD Dwarf, MOD Duo and MOD Duo X** and built with the MOD Cloud Builder.
**Tested only on the MOD Dwarf.** It should work on the Duo and Duo X, but I haven't been able to test it there. Feedback is welcome.

## Known issue: help wanted

I have a gain problem on my own Dwarf: I get crackling or clipping-like distortion on loud, low notes with lots of plugins, not just this one, even though my input gain isn't clipping. I haven't found the cause yet. Bass Prism's output stays below 0 dBFS because of its soft ceiling, and the Low band itself measures clean in my tests, so I don't think the plugin is the cause, but I can't be sure.

**If you hear clipping or distortion in the lows, please tell me.** It would help to know:
- your device (Dwarf, Duo or Duo X) and your input gain setting,
- the Low Comp, Low Level and Low/Mid Split settings,
- whether it still happens with Bass Prism on bypass, or with Output turned down.

Thanks for trying it!

## Building from source

The Cloud Builder recipes above are self-contained. To build the mono plugin from the separate source files you need the [DPF](https://github.com/DISTRHO/DPF) framework:

1. Check out DPF (the recipe uses commit `61d38eb638449647fb8395a35c5b8dab7e981ba7`).
2. Copy the `src/` folder to `examples/bass-prism/` inside DPF.
3. Run `make NOOPT=true lv2_dsp` in that folder. The result is `bass-prism_dsp.so`.
4. Put it in a `bass-prism.lv2` folder together with the files from `bundle/bass-prism.lv2/` (the `.ttl` files and the `modgui` folder).

## Project layout

| Path | What it is |
|---|---|
| `bass-prism.mk` | Self-contained mono recipe for the MOD Cloud Builder |
| `bass-prism-stereo.mk` | Self-contained stereo recipe, including its source, controls and pedal artwork |
| `src/` | The plugin source code (C++, built with DPF) |
| `bundle/bass-prism.lv2/` | The LV2 description files (`.ttl`) and the pedal face (`modgui`) |
| `docs/` | Pictures |

## Feedback

Found a bug or have an idea? Please open an issue. Bass Prism was only tested on the MOD Dwarf so far, so reports from the Duo and Duo X are especially welcome.

## Licence

MIT, see [LICENSE](LICENSE). Built with [DPF](https://github.com/DISTRHO/DPF) (ISC licence).
