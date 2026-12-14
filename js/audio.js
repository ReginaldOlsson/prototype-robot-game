/**
 * Real-Physics Gauss Coilgun & Robotics Audio Engine
 * - Auto-loads any drop-in real recordings placed in ./audio/ (e.g. YouTube coilgun samples)
 * - Falls back cleanly to a multi-layer physical WebAudio model:
 *     * Capacitor bank boost-converter whine (sweeping 1.7 kHz -> 6.5 kHz)
 *     * 8-stage sequential electromagnetic armature snap + IGBT relay click
 *     * Charge-scaled supersonic steel-slug air crack (silent thwack at low charge!)
 *     * Steel-on-aluminum chassis clang + electrical arc short
 *     * Unitree H1 brushless actuator step & servo whirr
 *     * Livox Mid-360 LiDAR sweep ping & RF mesh packet alert
 */

export class RoboticsAudio {
  constructor() {
    this.ctx = null;
    this.master = null;
    this.buffers = {};
    this.chargeOsc = null;
    this.chargeSubOsc = null;
    this.chargeGain = null;
    this.ready = false;
  }

  async init() {
    if (this.ctx) {
      if (this.ctx.state === 'suspended') await this.ctx.resume();
      return;
    }
    const AC = window.AudioContext || window.webkitAudioContext;
    this.ctx = new AC();
    this.master = this.ctx.createGain();
    this.master.gain.value = 0.72;

    // Subtle dynamics compressor so full-charge Gauss cracks stay punchy without clipping
    const comp = this.ctx.createDynamicsCompressor();
    comp.threshold.value = -10;
    comp.ratio.value = 6;
    this.master.connect(comp);
    comp.connect(this.ctx.destination);

    this.ready = true;
    this._tryLoadCustomSamples();
  }

  async _tryLoadCustomSamples() {
    try {
      const resp = await fetch('./audio/manifest.json', { method: 'GET' });
      if (!resp.ok) return;
      const manifest = await resp.json();
      const slots = manifest.slots || {};
      for (const [slot, filename] of Object.entries(slots)) {
        if (!filename) continue;
        const r = await fetch(`./audio/${filename}`);
        if (r.ok) {
          const ab = await r.arrayBuffer();
          this.buffers[slot] = await this.ctx.decodeAudioData(ab);
          console.info(`[Audio] Loaded custom real-world sample: ${slot} -> ${filename}`);
        }
      }
    } catch {
      // Manifest absent or empty; procedural real-physics coilgun audio handles all slots cleanly
    }
  }

  _playBuffer(slot, gainVal = 1.0, rate = 1.0) {
    const buf = this.buffers[slot];
    if (!buf || !this.ctx) return false;
    const src = this.ctx.createBufferSource();
    src.buffer = buf;
    src.playbackRate.value = rate;
    const g = this.ctx.createGain();
    g.gain.value = gainVal;
    src.connect(g);
    g.connect(this.master);
    src.start();
    return true;
  }

  _noiseBuffer(durSec = 0.25) {
    const len = Math.floor(this.ctx.sampleRate * durSec);
    const buf = this.ctx.createBuffer(1, len, this.ctx.sampleRate);
    const ch = buf.getChannelData(0);
    for (let i = 0; i < len; i++) ch[i] = Math.random() * 2 - 1;
    return buf;
  }

  // Continuous rising DC-DC boost converter whine while charging capacitor bank (charge in [0, 1])
  updateChargeWhine(active, chargeLevel) {
    if (!this.ready || !this.ctx) return;
    const now = this.ctx.currentTime;

    if (active) {
      if (!this.chargeOsc) {
        this.chargeOsc = this.ctx.createOscillator();
        this.chargeSubOsc = this.ctx.createOscillator();
        this.chargeGain = this.ctx.createGain();
        const filt = this.ctx.createBiquadFilter();
        filt.type = 'bandpass';
        filt.frequency.value = 3400;
        filt.Q.value = 3.0;

        this.chargeOsc.type = 'sawtooth';
        this.chargeSubOsc.type = 'triangle';
        this.chargeGain.gain.setValueAtTime(0.0001, now);

        this.chargeOsc.connect(filt);
        this.chargeSubOsc.connect(filt);
        filt.connect(this.chargeGain);
        this.chargeGain.connect(this.master);

        this.chargeOsc.start(now);
        this.chargeSubOsc.start(now);
      }
      // Real capacitor boost converter pitch rises steeply with stored voltage (0 -> 450V)
      const freq = 1450 + Math.pow(chargeLevel, 1.35) * 4900;
      this.chargeOsc.frequency.setTargetAtTime(freq, now, 0.03);
      this.chargeSubOsc.frequency.setTargetAtTime(freq * 0.502, now, 0.03);
      const targetVol = 0.025 + chargeLevel * 0.085;
      this.chargeGain.gain.setTargetAtTime(targetVol, now, 0.03);
    } else if (this.chargeGain) {
      this.chargeGain.gain.setTargetAtTime(0.0001, now, 0.025);
      if (this.chargeGain.gain.value < 0.001 && this.chargeOsc) {
        try {
          this.chargeOsc.stop(now + 0.05);
          this.chargeSubOsc.stop(now + 0.05);
        } catch {}
        this.chargeOsc = null;
        this.chargeSubOsc = null;
        this.chargeGain = null;
      }
    }
  }

  // Real-world multi-stage electromagnetic coilgun discharge (charge in [0.15, 1.0])
  playGaussFire(charge = 0.85, distance = 0.0) {
    if (!this.ready || !this.ctx) return;
    const att = 1.0 / (1.0 + distance * 0.08);
    if (att < 0.03) return;

    const slot = charge > 0.6 ? 'gauss_fire_full' : 'gauss_fire_low';
    if (this._playBuffer(slot, att * (0.45 + 0.55 * charge), 0.94 + Math.random() * 0.12)) {
      return;
    }

    const now = this.ctx.currentTime;

    // Layer 1: Solid-state IGBT switching snap + 8-stage ultra-fast armature ripple (~6ms total!)
    const snapOsc = this.ctx.createOscillator();
    const snapGain = this.ctx.createGain();
    snapOsc.type = 'square';
    snapOsc.frequency.setValueAtTime(1650 + charge * 900, now);
    snapOsc.frequency.exponentialRampToValueAtTime(140, now + 0.028);
    snapGain.gain.setValueAtTime(0.28 * att * (0.4 + 0.6 * charge), now);
    snapGain.gain.exponentialRampToValueAtTime(0.0008, now + 0.036);
    snapOsc.connect(snapGain);
    snapGain.connect(this.master);
    snapOsc.start(now);
    snapOsc.stop(now + 0.04);

    // Layer 2: Electromagnetic mechanical coil THWACK (low-mid woody/metallic punch — NO gunpowder boom!)
    const thump = this.ctx.createOscillator();
    const thumpGain = this.ctx.createGain();
    thump.type = 'triangle';
    thump.frequency.setValueAtTime(240 + charge * 130, now);
    thump.frequency.exponentialRampToValueAtTime(58, now + 0.065);
    thumpGain.gain.setValueAtTime(0.42 * att * (0.35 + 0.65 * charge), now);
    thumpGain.gain.exponentialRampToValueAtTime(0.001, now + 0.08);
    thump.connect(thumpGain);
    thumpGain.connect(this.master);
    thump.start(now);
    thump.stop(now + 0.085);

    // Layer 3: High-velocity air displacement / supersonic whip-crack (emerges above 55% charge!)
    const noise = this.ctx.createBufferSource();
    noise.buffer = this._noiseBuffer(0.16);
    const hp = this.ctx.createBiquadFilter();
    hp.type = 'bandpass';
    hp.frequency.setValueAtTime(1900 + charge * 2800, now);
    hp.Q.value = 1.4;
    const nGain = this.ctx.createGain();
    const crackAmp = charge > 0.55 ? (0.18 + (charge - 0.55) * 1.15) : 0.09;
    nGain.gain.setValueAtTime(crackAmp * att, now);
    nGain.gain.exponentialRampToValueAtTime(0.0008, now + 0.045 + charge * 0.09);
    noise.connect(hp);
    hp.connect(nGain);
    nGain.connect(this.master);
    noise.start(now);

    // Layer 4: Subtle post-shot magazine solenoid feed click (140ms later)
    if (distance < 2.0) {
      const clk = this.ctx.createOscillator();
      const clkG = this.ctx.createGain();
      clk.type = 'sine';
      clk.frequency.setValueAtTime(1100, now + 0.14);
      clk.frequency.exponentialRampToValueAtTime(320, now + 0.165);
      clkG.gain.setValueAtTime(0.06, now + 0.14);
      clkG.gain.exponentialRampToValueAtTime(0.0005, now + 0.17);
      clk.connect(clkG);
      clkG.connect(this.master);
      clk.start(now + 0.14);
      clk.stop(now + 0.175);
    }
  }

  // Steel dowel slug striking aluminum/steel robot chassis or camera glass
  playMetalImpact(critical = false, distance = 4.0) {
    if (!this.ready || !this.ctx) return;
    const att = 1.0 / (1.0 + distance * 0.05);
    if (this._playBuffer('gauss_impact_metal', att * (critical ? 1.0 : 0.7), critical ? 1.25 : 0.95)) {
      return;
    }
    const now = this.ctx.currentTime;
    const freqs = critical ? [980, 1620, 2740, 4120] : [420, 790, 1340];
    for (const f of freqs) {
      const o = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      o.type = 'triangle';
      o.frequency.setValueAtTime(f * (0.95 + Math.random() * 0.1), now);
      o.frequency.exponentialRampToValueAtTime(f * 0.72, now + (critical ? 0.24 : 0.14));
      g.gain.setValueAtTime(0.16 * att, now);
      g.gain.exponentialRampToValueAtTime(0.0008, now + (critical ? 0.26 : 0.15));
      o.connect(g);
      g.connect(this.master);
      o.start(now);
      o.stop(now + 0.28);
    }
  }

  // Unitree H1 metallic footstep + subtle brushless actuator whirr
  playServoStep(running = false, crouched = false) {
    if (!this.ready || !this.ctx) return;
    if (this._playBuffer('servo_step', crouched ? 0.22 : running ? 0.65 : 0.4, running ? 1.18 : 0.96)) {
      return;
    }
    const now = this.ctx.currentTime;
    const vol = crouched ? 0.07 : running ? 0.22 : 0.13;
    // Rubber-on-concrete foot thud
    const o = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    o.type = 'sine';
    o.frequency.setValueAtTime(running ? 115 : 88, now);
    o.frequency.exponentialRampToValueAtTime(34, now + 0.075);
    g.gain.setValueAtTime(vol, now);
    g.gain.exponentialRampToValueAtTime(0.001, now + 0.085);
    o.connect(g);
    g.connect(this.master);
    o.start(now);
    o.stop(now + 0.09);

    // Subtle actuator whine pulse
    const s = this.ctx.createOscillator();
    const sg = this.ctx.createGain();
    s.type = 'sine';
    s.frequency.setValueAtTime(running ? 680 : 480, now);
    s.frequency.linearRampToValueAtTime(running ? 520 : 390, now + 0.09);
    sg.gain.setValueAtTime(vol * 0.18, now);
    sg.gain.exponentialRampToValueAtTime(0.0005, now + 0.1);
    s.connect(sg);
    sg.connect(this.master);
    s.start(now);
    s.stop(now + 0.11);
  }

  playLidarPing() {
    if (!this.ready || !this.ctx) return;
    const now = this.ctx.currentTime;
    const o = this.ctx.createOscillator();
    const g = this.ctx.createGain();
    o.type = 'sine';
    o.frequency.setValueAtTime(840, now);
    o.frequency.exponentialRampToValueAtTime(2200, now + 0.14);
    g.gain.setValueAtTime(0.09, now);
    g.gain.exponentialRampToValueAtTime(0.0008, now + 0.22);
    o.connect(g);
    g.connect(this.master);
    o.start(now);
    o.stop(now + 0.24);
  }

  playRFAlert() {
    if (!this.ready || !this.ctx) return;
    const now = this.ctx.currentTime;
    for (let i = 0; i < 3; i++) {
      const t = now + i * 0.095;
      const o = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      o.type = 'square';
      o.frequency.setValueAtTime(1480 + i * 240, t);
      g.gain.setValueAtTime(0.085, t);
      g.gain.exponentialRampToValueAtTime(0.0008, t + 0.07);
      o.connect(g);
      g.connect(this.master);
      o.start(t);
      o.stop(t + 0.075);
    }
  }

  playBatteryPickup() {
    if (!this.ready || !this.ctx) return;
    const now = this.ctx.currentTime;
    const freqs = [520, 780, 1040];
    freqs.forEach((f, idx) => {
      const t = now + idx * 0.065;
      const o = this.ctx.createOscillator();
      const g = this.ctx.createGain();
      o.type = 'triangle';
      o.frequency.setValueAtTime(f, t);
      g.gain.setValueAtTime(0.11, t);
      g.gain.exponentialRampToValueAtTime(0.0008, t + 0.09);
      o.connect(g);
      g.connect(this.master);
      o.start(t);
      o.stop(t + 0.1);
    });
  }
}
