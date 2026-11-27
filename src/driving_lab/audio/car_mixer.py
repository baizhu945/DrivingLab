"""Mix local car-bank instruments and car-script media into stereo PCM."""
from collections import OrderedDict
from dataclasses import dataclass
import math
from pathlib import Path
import subprocess

import numpy as np


RATE = 48000
FADE_FRAMES = RATE // 80
CACHE_BYTES = 96 * 1024**2
MEDIA_SECONDS = 120
DEMUXERS = {".wav": "wav", ".mp3": "mp3", ".flac": "flac",
            ".ogg": "ogg", ".opus": "ogg", ".aac": "aac", ".m4a": "mov"}


def decode_media(path):
    """Open one local regular audio file. The decoder can access only the two pipes."""
    path = Path(path)
    demux = DEMUXERS.get(path.suffix.lower())
    if not demux or not path.is_file() or path.stat().st_size > 96 * 1024**2:
        raise ValueError("Unsupported or oversized car media file")
    args = ["ffmpeg", "-nostdin", "-v", "error", "-protocol_whitelist", "pipe",
            "-f", demux, "-i", "pipe:0", "-map", "0:a:0", "-vn", "-sn", "-dn",
            "-t", str(MEDIA_SECONDS+1), "-ac", "2", "-ar", str(RATE), "-f", "f32le", "pipe:1"]
    with path.open("rb") as source:
        result = subprocess.run(args, stdin=source, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL,
                                timeout=15, check=False, creationflags=getattr(subprocess, "CREATE_NO_WINDOW", 0))
    if result.returncode or not result.stdout or len(result.stdout) % 8:
        raise ValueError(f"Could not decode {path.name}")
    pcm = np.frombuffer(result.stdout, dtype="<f4").reshape(-1, 2)
    if len(pcm) > RATE*MEDIA_SECONDS:
        raise ValueError(f"Car media exceeds {MEDIA_SECONDS} seconds")
    return RATE, pcm


@dataclass
class Voice:
    rate: float
    pcm: np.ndarray
    loop: bool
    position: float = 0.
    gain: float = 0.
    target: float = 0.
    pitch: float = 1.
    target_pitch: float = 1.
    releasing: bool = False
    loop_start: int = 0
    loop_end: int = 0

    def add(self, out):
        """Interpolate from source time; retain gain, pitch and fractional phase across calls."""
        n = len(out)
        rate_ratio = self.rate / RATE
        ticks = np.arange(n, dtype=np.float64)
        # Limit ramp length independently of SDL buffer size.
        fade = min(n, FADE_FRAMES)
        gains = np.full(n, self.target, np.float32)
        gain_step = (self.target - self.gain) / FADE_FRAMES
        gains[:fade] = self.gain + (ticks[:fade]+1)*gain_step
        self.gain = float(gains[-1])
        if abs(self.target-self.gain) < 1e-5:
            self.gain = self.target

        delta = self.target_pitch - self.pitch
        if abs(delta) > 1e-6:
            steps = self.pitch + np.minimum((ticks+1)/FADE_FRAMES, 1.)*delta
            self.pitch = float(steps[-1])
            pos = self.position + np.concatenate(([0.], np.cumsum(steps[:-1])))*rate_ratio
            self.position = float(pos[-1] + steps[-1]*rate_ratio)
        else:
            pos = self.position + ticks*(self.pitch*rate_ratio)
            self.position += n*self.pitch*rate_ratio
        length = len(self.pcm)
        if self.loop:
            lo, hi = self.loop_start, self.loop_end or length
            if not 0 <= lo < hi <= length:
                lo, hi = 0, length
            crossed = pos >= hi
            pos[crossed] = lo + (pos[crossed]-lo) % (hi-lo)
            if self.position >= hi:
                self.position = lo + (self.position-lo) % (hi-lo)
        else:
            available = np.searchsorted(pos, length)
            pos = pos[:available]
            gains = gains[:available]
        idx = pos.astype(np.intp)
        if self.loop:
            nxt = np.where(idx+1 >= hi, lo, idx+1)
        else:
            nxt = np.minimum(idx+1, length-1)
        fraction = (pos - idx).astype(np.float32)[:,None]
        frames = self.pcm[idx] + fraction*(self.pcm[nxt] - self.pcm[idx])
        out[:len(frames)] += gains[:,None]*frames
        return not ((not self.loop and self.position >= length)
                    or (self.releasing and self.gain == 0.))


def parameter_match(sample, params):
    # Unknown custom parameters stay at zero until a producer supplies them.
    for name, (lo, hi) in sample.ranges.items():
        value = params.get(name.casefold(), 0.)
        if value < lo-1e-6 or value > hi+1e-6:
            return False
    return True


def instrument_levels(sample, params):
    if hasattr(sample, "levels"):
        gain, pitch = sample.levels(params)
    else:
        gain = 10 ** (max(-100., min(24., sample.gain_db)) / 20)
        pitch = 2 ** (max(-48., min(48., sample.pitch_semitones)) / 12)
    if not (math.isfinite(gain) and math.isfinite(pitch)) or gain <= 0 or pitch <= 0:
        return 0., 1.
    return min(gain,16.), max(.0625, min(16.,pitch))


class CarMixer:
    def __init__(self, bank, report=None, shared=None, levels=None):
        self.levels = dict(ENGINE=1., TYRES=.5, WIND=.4, SURFACES=.9) | (levels or {})
        self.sources = {role: source for source in (shared, bank) if source for role in source.events}
        self.report = report
        self.cache = OrderedDict()
        self.cache_bytes = 0
        self.failed = set()
        self.reset()

    def reset(self):
        self.voices = {}
        self.eligible = set()
        self.shift_event = None
        self.serial = 0

    def _audio(self, key, load):
        if key in self.cache:
            self.cache.move_to_end(key)
            return self.cache[key]
        if key in self.failed:
            return None
        try:
            rate, data = load()
            pcm = np.asarray(data, dtype=np.float32)
            if pcm.ndim == 1:
                pcm = pcm[:,None]
            if (pcm.ndim != 2 or pcm.shape[1] not in (1,2) or len(pcm)==0
                    or not 1000 <= rate <= 384000 or pcm.nbytes > CACHE_BYTES
                    or not np.isfinite(pcm).all()):
                raise ValueError("Unsupported source audio format or size")
        except (OSError, ValueError, RuntimeError, subprocess.SubprocessError) as exc:
            self.failed.add(key)
            if self.report:
                self.report(str(exc))
            return None
        while self.cache and self.cache_bytes + pcm.nbytes > CACHE_BYTES:
            _, (_, removed) = self.cache.popitem(last=False)
            self.cache_bytes -= removed.nbytes
        self.cache[key] = rate, pcm
        self.cache_bytes += pcm.nbytes
        return rate, pcm

    def _bank_audio(self, role, sample):
        bank = self.sources[role]
        return self._audio(("sample", bank, sample.index), lambda: bank.pcm(sample))

    def _retire(self, key):
        voice = self.voices.pop(key, None)
        if voice is not None:
            self.serial += 1
            voice.target = 0.
            voice.releasing = True
            self.voices["tail", self.serial] = voice

    def media(self, events):
        for event in events:
            key = ("media", event.player_id)
            if event.action == "play":
                self._retire(key)
                audio = self._audio(("file", event.path), lambda: decode_media(event.path))
                if audio is not None:
                    self.voices[key] = Voice(*audio, event.loop, target=.75*event.volume)
            elif event.action == "stop":
                self._retire(key)
            elif key in self.voices:
                self.voices[key].target = .75*event.volume
                self.voices[key].loop = event.loop

    def shift(self, up, inside):
        self.shift_event = bool(up), bool(inside)

    def _role(self, base, inside, fallback=True):
        preferred = base if inside and base=="transmission" else base+("_int" if inside else "_ext")
        if preferred in self.sources:
            return preferred
        if fallback:
            for key in (base, base+"_int", base+"_ext"):
                if key in self.sources:
                    return key
        return None

    def _layers(self, params, inside):
        speed = abs(params.get("speed",0.))
        moving = min(1., speed / 10)
        shaft_moving = min(1., abs(params.get("drivetrain_speed", speed)) / 10)
        rpm = params.get("rpms",0.)
        # Prefer the authored transmission for an external view with no engine_ext.
        drive = self._role("transmission", inside)
        engine = self._role("engine", inside, fallback=not drive)
        if params.get("electric") and drive:
            # Wheel RPM drives the transmission; it is not the RPM of a
            # mechanical engine disconnected by the car's physics script.
            engine = None
        # The AC audio SDK assigns skid_int to all attached driving cameras,
        # including chase and nose. skid_ext is the trackside camera event.
        skid = self._role("skid", True)
        motor = self.levels["ENGINE"]
        tyres = self.levels["TYRES"]
        squeal = min(1., max(0., params.get("skid", 0.)))
        car_roles = ((engine, motor*.6 if rpm>1 else 0.),
                     (drive, motor*.55*shaft_moving), ("wheel", tyres*.12*moving),
                     ("wind", self.levels["WIND"]*.22*min(1., (speed/100)**1.5)))

        roles = [(role, role, volume, 1., params) for role, volume in car_roles]
        roles.append((skid, skid, tyres*.42*squeal*max(moving, shaft_moving), 1.,
                      dict(params, decay=1.-squeal)))
        # Each tyre can run over a different surface. Group equal materials so that
        # one continuous loop grows with the number of wheels in contact.
        for (name, pitch), coverage in params.get("surfaces", {}).items():
            role = "surfaces/" + name
            roles.append(((role, pitch), role, self.levels["SURFACES"]*moving*coverage, pitch, dict(params, decay=0.)))
        if params.get("scraping"):
            role = "collisions/track/scrape"
            roles.append((role, role, moving, 1., dict(params, decay=0.)))
        active = set()
        for emitter, role, volume, tuning, inputs in roles:
            if role not in self.sources or volume < 1e-5:
                continue
            current = []
            for i,sample in enumerate(self.sources[role].events[role]):
                if parameter_match(sample, inputs):
                    gain, pitch = instrument_levels(sample, inputs)
                    if gain > .0001:
                        current.append(((emitter,i), sample, gain, pitch*tuning))
            # Multiple instruments can occupy the same parameter lane. Preserve their
            # relative levels while allowing headroom at authored crossovers.
            norm = max(1., math.sqrt(sum(g*g for _,_,g,_ in current)))
            for key, sample, gain, pitch in current:
                active.add(key)
                if key not in self.voices and (key not in self.eligible or sample.loop):
                    audio = self._bank_audio(role, sample)
                    if audio:
                        self.voices[key] = Voice(*audio, sample.loop, pitch=pitch,
                                                 loop_start=getattr(sample,"loop_start",0) or 0,
                                                 loop_end=getattr(sample,"loop_end",0) or 0)
                voice = self.voices.get(key)
                if voice:
                    voice.target = volume*gain/norm
                    voice.target_pitch = pitch
        for key in self.eligible-active:
            self._retire(key)
        self.eligible = active

    def _one_shot(self, role, params, volume):
        if role not in self.sources:
            return
        eligible = [s for s in self.sources[role].events[role] if parameter_match(s, params)]
        if eligible:
            sample = eligible[self.serial % len(eligible)]
            gain, pitch = instrument_levels(sample, params)
            audio = self._bank_audio(role, sample)
            if audio is not None:
                self.serial += 1
                self.voices["cue", self.serial] = Voice(*audio, False, pitch=pitch,
                                                       target_pitch=pitch, target=volume*gain)

    def impact(self, speed_kmh):
        self._one_shot("collisions/track/hit", {"impact_speed": speed_kmh}, 1.)

    def render(self, frames, params, inside):
        out = np.zeros((frames,2), dtype=np.float32)
        if not frames:
            return out
        self._layers(params, inside)
        if self.shift_event is not None:
            up, cabin = self.shift_event
            self._one_shot(self._role("gear", cabin), dict(params, state=float(up)), .5)
        self.shift_event = None
        for key,voice in tuple(self.voices.items()):
            if not voice.add(out):
                del self.voices[key]
        # Preserve the sample waveform and apply a soft ceiling only near clipping.
        peaks = np.abs(out) > .9
        if peaks.any():
            loud = out[peaks]
            out[peaks] = np.sign(loud) * (.9 + .1*np.tanh((abs(loud)-.9)/.1))
        return out
