# Custom Real-World Audio Override Slots (YouTube Coilgun Recordings)

Drop any real-world `.wav`, `.mp3`, or `.ogg` clips extracted from real coilgun / Gauss rifle videos (e.g. Arcflash Labs GR-1 Anvil, EMG-01B, or DIY multi-stage coilgun test demos) into this directory using the filenames below.

`js/audio.js` automatically detects and loads these files on startup and seamlessly falls back to its physically modeled coilgun WebAudio synthesizer for any missing slot:

- `gauss_charge.wav` — High-voltage capacitor bank / DC-DC boost converter charging whine
- `gauss_fire_low.wav` — Low-charge / subsonic steel slug discharge (quiet mechanical thwack)
- `gauss_fire_full.wav` — Full-charge 450V discharge (sharp armature snap + supersonic air crack)
- `gauss_impact_metal.wav` — Steel slug impacting aluminum/steel robot chassis
- `servo_step.wav` — Unitree H1 brushless actuator footstep + subtle joint whirr
