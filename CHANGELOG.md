# Changelog

## 1.2

- Cabinet IR loader: a new CAB section on the pedal face.
  - **IR** button: pick a speaker cabinet impulse response (.wav) from the device's "Speaker Cabinets IRs" folder. The loaded file's name is shown under CAB.
  - **ON** switch (default on): turns the cabinet on or off.
  - **LOW THRU** switch (default off): off = only the Mid and High bands go through the cabinet and the Low band stays clean; on = all three bands go through it.
  - Loudness is matched automatically, so a new cabinet does not jump in volume. No added latency, and short fades so switching or changing files does not click.
  - With no file loaded, or with ON switched off, the sound is exactly the same as version 1.1.
  - Reads most WAV files (8/16/24/32-bit, 32/64-bit float, mono or stereo, any common sample rate); the first 2048 samples are used (about 43 ms at 48 kHz).
- The settings screen has a new Cab group (Cab, Low thru Cab) and a Cab IR file picker.
- Pedal face tidy-up: the INPUT label is now part of the face picture.
- After updating, load your pedalboard again once (two hidden ports were added for the file picker; your settings are kept).

## 1.1

- Mute buttons for each band on the pedal face.
- The INPUT label above the Feed switch is now centred.

## 1.0 (first release)

- Three-band parallel bass distortion: clean levelled Low band, driven Mid and High bands
- Controls: Low Comp, Low/Mid/High Level (-48 to 0 dB), Mid Drive, High Drive, Low/Mid Split, Mid/High Split, Output
- Feed switch: DI / PRE-DRIVEN
- Low, Mid and High Mute switches (settings screen)
- Soft ceiling on the output so the plugin does not hard-clip
- Custom worn-metal pedal face
- One recipe builds for MOD Dwarf, MOD Duo and MOD Duo X (tested on the Dwarf only)
- Free and open source under the MIT licence
