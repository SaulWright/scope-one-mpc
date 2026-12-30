# Scope One

A stereo goniometer (phase scope) and stereo utility for Akai MPC standalone, by Sun of a Pitch.
Insert it on a track, a program or the master and watch what you hear; fix the stereo image with
the tools beside it. With every tool at its default the audio passes through unchanged.

![Scope One](screenshots/scope-one.png)

**Manual:** [Scope One User Guide (PDF)](docs/Scope-One-User-Guide.pdf)

Tested on the MPC One G2 with MPC OS 3.11.0. Needs MPC OS 3.10.1 or later to install by folder copy.

## Display

- **Scope**: vertical = mid (L+R), horizontal = side. Left alone draws along the L diagonal,
  right alone along the R diagonal, mono a vertical line, out of phase a horizontal one.
  The MPC cannot draw freely in a plugin screen, so the scope is a grid of 21 x 21 tiles over a
  colour layer: the plugin follows the trace through the grid and each tile shows a black mask
  with the matching thin, antialiased line piece cut out (6 points per edge plus the corners),
  about 20 times a second. Each picture is a short connected stretch of the trace; Afterglow
  keeps earlier pictures for up to 0.5 s. Where two strands cross in one tile, only one is shown.
- **Correlation** bar and readout (-1 .. +1), **L/R LED meters** (-60 .. +6 dB, 3 dB per LED),
  **PHASE** lamp (lights below -0.1 correlation, held 0.5 s).
- **Colour**: neon green, neon yellow, neon blue, white.
- **Line Style** (button at the top of the screen, also in full screen): **Smooth**, a thin
  antialiased line, or **LED Bars**, an LED panel of 21 x 21 LEDs where every column lights the
  vertical extent of the trace (the outer LEDs of each bar brighter; Afterglow sets how fast the
  bars fall back). The plugin chooses every tile's picture itself in both styles.
- **Auto Gain** keeps the trace readable; off, **Zoom** sets the size (0 dB = full scale on the diamond).
- **Scope Only**: the display fills the whole screen with nothing else on it. Tap the icon at the
  top right (or turn the Q-Link) to get the controls back.

## Tools (signal order)

DC Filter (5 Hz) -> Phase L / Phase R (polarity) -> Channels (Stereo, Left, Right, Swap) ->
Width (0 % mono .. 100 % .. 200 %) / Mono -> Bass Mono (side below Bass Freq removed, 24 dB/oct,
20..500 Hz) -> Pan (balance) -> Gain (-35 .. +35 dB) / Mute. All switches are click-free.

## Presets

Neutral, Mono Check, Bass Mono 120, Wide Master, Left Only, Right Only, Swap L/R, Fix Phase R.

## MPC Sample (Knob FX)

Knobs: Gain, Width, Bass Hz. SHIFT: Pan, Bass Mono, Mono. (No display on the MPC Sample.)

## CPU and notes

About 0.2 % of one desktop core; a few percent on the MPC. The display values are hidden
parameters the plugin reports to the host only when they change (several hundred to about a
thousand per second with busy music). The display
was tested on the MPC One G2.

## Build

Needs the [MPC Plugin SDK](https://github.com/inmusic-software/mpc-plugin-builder-sdk). Put this repository in the
SDK folder as `plugins/Scope One`, then run from the SDK folder:

    python3 tools/build.py "plugins/Scope One"          # once, for build/params.json
    python3 "plugins/Scope One/art/make_skins.py"       # draws the skin into skins/
    python3 tools/build.py "plugins/Scope One"
    python3 tools/package.py "plugins/Scope One"

## Credits and licences

Code: MIT, see [LICENSE](LICENSE), which also lists what it does not cover (name and logo). Artwork drawn by art/make_skins.py (original). Text: Inter (SIL Open Font License),
baked into the images. Sun of a Pitch logo: supplied by its owner. Inspired by the idea of a
plain software goniometer; no code, art or names from any other product.
