"""Read sample instruments from an unpacked car's FMOD Studio FEV/FSB5 bank."""
from collections import defaultdict
from dataclasses import dataclass
import io
import math
import os
from pathlib import Path
import re
import selectors
import shutil
import struct
import subprocess
import time
import uuid
import wave

import numpy as np


@dataclass(frozen=True)
class Automation:
    parameter: str
    property: int  # Studio instrument/bus volume, pitch, or fade level
    points: tuple
    mapping: tuple

    def value(self, x):
        def linear(table, v):
            if v <= table[0][0]:
                return table[0][1]
            for (x0, y0), (x1, y1) in zip(table, table[1:]):
                if v < x1:
                    return y0 + (y1-y0)*(v-x0)/(x1-x0)
            return table[-1][1]
        value = linear(self.points, x)
        return linear(self.mapping, value) if self.mapping else value


@dataclass
class BankSample:
    index: int  # vgmstream uses one-based subsong numbers
    name: str
    ranges: dict[str, tuple[float, float]]
    gain_db: float
    pitch_semitones: float
    loop: bool
    automation: tuple = ()
    loop_start: int | None = None
    loop_end: int | None = None
    autopitch: tuple = ()

    @property
    def has_pitch_automation(self):
        return bool(self.autopitch) or any(a.property == 1 and len(set(y for _, y in a.points)) > 1
                                           for a in self.automation)

    def levels(self, parameters):
        """Linearized Studio property curves; returns linear gain and frequency ratio."""
        db, pitch, fade = self.gain_db, self.pitch_semitones, 1.
        for curve in self.automation:
            x = parameters.get(curve.parameter)
            if x is None:
                continue
            value = curve.value(x)
            if curve.property == 0:
                db += value
            elif curve.property == 1:
                pitch += value
            else:
                fade *= max(0., min(1., value))
        ratio = 2.**(max(-72., min(72., pitch))/12)
        for name, root in self.autopitch:
            ratio *= max(0., parameters.get(name, root)) / root
        return fade * 10.**(max(-100., min(24., db))/20), ratio


def _chunks(data, start=0, end=None):
    end = len(data) if end is None else end
    while start + 8 <= end:
        key, size = struct.unpack_from('<4sI', data, start)
        a = start + 8
        b = a + size
        if b > end:
            raise ValueError("Truncated FMOD metadata chunk")
        yield key, a, b
        start = b + (size & 1)


@dataclass(frozen=True)
class Subsong:
    frames: int
    channels: int
    rate: int
    offset: int
    pcm16: bool
    loop_start: int | None
    loop_end: int | None


def _sample_headers(table, count, data_offset, data_size, little_pcm16):
    """Frame counts and optional embedded loop points from variable-length FSB5 descriptors."""
    output = []
    offset = 0
    for _ in range(count):
        if offset+8 > len(table):
            raise ValueError("Truncated FSB5 sample descriptor")
        mode, = struct.unpack_from('<Q', table, offset)
        frames = mode >> 34
        stream_offset = ((mode >> 7) & 0x7ffffff)*32
        channels = (1,2,6,8)[(mode >> 5) & 3]
        rates = (4000,8000,11000,11025,16000,22050,24000,32000,44100,48000,96000)
        code = (mode >> 1) & 15
        if code >= len(rates):
            raise ValueError("Invalid FSB5 sample rate")
        rate = rates[code]
        offset += 8
        extra = mode & 1
        loop_start = loop_end = None
        while extra:
            if offset+4 > len(table):
                raise ValueError("Truncated FSB5 extra descriptor")
            flags, = struct.unpack_from('<I', table, offset)
            size = (flags >> 1) & 0xffffff
            offset += 4
            if offset+size > len(table):
                raise ValueError("Invalid FSB5 extra data size")
            kind = flags >> 25
            if kind == 1 and size >= 1:
                channels = table[offset]
            elif kind == 2 and size >= 4:
                rate, = struct.unpack_from('<I', table, offset)
            elif kind == 3 and size >= 8:
                first, last = struct.unpack_from('<II', table, offset)
                if first <= last < frames:
                    loop_start, loop_end = first, last+1
            offset += size
            extra = flags & 1
        if not 0 <= stream_offset < data_size or not 0 < channels <= 64 or not 0 < rate <= 384000:
            raise ValueError("Invalid FSB5 audio format or sample offset")
        output.append(Subsong(frames, channels, rate, data_offset+stream_offset,
                              little_pcm16 and channels <= 2, loop_start, loop_end))
    for i, stream in enumerate(output):
        limit = output[i+1].offset if i+1 < count else data_offset + data_size
        if stream.offset >= limit or (stream.pcm16 and stream.frames*stream.channels*2 > limit-stream.offset):
            raise ValueError("Subsong extends past the FSB5 sample boundary")
    return output


def _metadata(path):
    project = None
    names = []
    with path.open('rb') as f:
        header = f.read(12)
        if len(header) != 12 or header[:4] != b'RIFF' or header[8:] != b'FEV ':
            raise ValueError("Expected an FMOD Studio FEV bank")
        end = 8 + struct.unpack_from('<I', header, 4)[0]
        if end > path.stat().st_size:
            raise ValueError("Truncated FMOD bank")
        while f.tell()+8 <= end:
            key, size = struct.unpack('<4sI', f.read(8))
            start = f.tell()
            if start + size > end:
                raise ValueError("Truncated FMOD bank chunk")
            if key == b'LIST' and f.read(4) == b'PROJ':
                if not 4 <= size <= 64*1024**2:
                    raise ValueError("Invalid FMOD project size")
                project = f.read(size-4)
            if key == b'SND ':
                if names:
                    raise ValueError("Multiple FSB containers in a Studio bank are unsupported")
                # FEV aligns the embedded FSB payload with zero padding.
                prefix = f.read(min(size, 4096))
                off = prefix.find(b'FSB5')
                if off < 0 or any(prefix[:off]):
                    raise ValueError("Unsupported FMOD sample bank")
                f.seek(start+off)
                head = f.read(60)
                if len(head) < 60:
                    raise ValueError("Truncated FSB5 header")
                version, count, headers, name_size, data_size = struct.unpack_from('<5I', head, 4)
                head_size = {0:64, 1:60}.get(version)
                if (head_size is None or not 0 < count <= 65535 or max(name_size,headers) > 32*1024**2
                        or off + head_size + headers + name_size + data_size != size):
                    raise ValueError("Invalid FSB5 sample table")
                f.seek(start+off+head_size)
                codec, = struct.unpack_from('<I', head,24)
                flags, = struct.unpack_from('<I', head,32) if version else (0,)
                descriptors = _sample_headers(f.read(headers), count,
                                              start+off+head_size+headers+name_size, data_size,
                                              codec == 2 and flags == 0)
                names = ['']*count
                if name_size:
                    f.seek(start+off+head_size+headers)
                    table = f.read(name_size)
                    if len(table) < count*4:
                        raise ValueError("Truncated FSB5 name table")
                    for i in range(count):
                        offset, = struct.unpack_from('<I', table, 4*i)
                        stop = table.find(b'\0', offset)
                        if offset < 4*count or stop < offset:
                            raise ValueError("Invalid FSB5 sample name")
                        names[i] = table[offset:stop].decode('utf-8', errors='replace')
            f.seek(start + size + (size & 1))
    if project is None or not names:
        raise ValueError("FMOD bank has no project or embedded samples")
    return project, names, descriptors


def _event_names(manifest):
    result = {}
    if manifest.is_file():
        with manifest.open(encoding='utf-8-sig', errors='replace') as f:
            for row in f:
                match = re.fullmatch(r'\s*\{([0-9a-fA-F-]{36})\}\s+event:/'
                                     r'(?:cars/[^/]+/([^/\s]+)|(collisions/track/(?:hit|scrape)|surfaces/[^/\s]+))\s*', row)
                if match:
                    try:
                        result[uuid.UUID(match[1]).bytes_le] = (match[2] or match[3]).casefold()
                    except ValueError:
                        continue
    return result


def _records(data):
    objects = defaultdict(dict)
    relevant = {b'EVTS', b'PMLS', b'PRMS', b'TLNS', b'WAIS', b'WAVS', b'EVIS', b'MUIS', b'MPGS',
                b'CTRS', b'CRVS', b'GBSS', b'MBSS'}
    for key, a, b in _chunks(data):
        if key != b'LIST' or data[a:a+4] not in relevant:
            continue
        for kind, p, q in _chunks(data, a+4, b):
            if kind in (b'WAV ', b'MAP ', b'CTRL', b'CURV'):
                item = data[p:q]
                objects[kind][item[:16]] = {kind:item}
            elif kind == b'LIST':
                group = data[p:p+4]
                parts = {}
                for k,u,v in _chunks(data,p+4,q):
                    if k != b'LIST':
                        parts[k] = data[u:v]
                    elif data[u:u+4] == b'PRPS':
                        parts[b'PRPS'] = data[u+4:v]
                if parts:
                    first = next(iter(parts.values()))
                    if len(first) >= 16:
                        objects[group][first[:16]] = parts
    return objects


def _refs(blob, known, start=0):
    for offset in range(start, len(blob)-15):
        ident = blob[offset:offset+16]
        if ident in known:
            yield offset, ident


def _property_curves(obj):
    result = defaultdict(list)
    for group in (b'WAIT', b'MUIT', b'EVIT', b'GBUS', b'MBUS'):
        for target, fields in obj[group].items():
            props = fields.get(b'PRPS', b'')
            for key,a,b in _chunks(props):
                if key != b'PROP' or b-a < 24:
                    continue
                prop, = struct.unpack_from('<I', props, a)
                if prop not in (0, 1, 4):
                    continue
                map_data = obj[b'MAP '].get(props[a+8:a+24], {}).get(b'MAP ', b'')
                mapping = tuple(struct.unpack_from('<ff',map_data,i) for i in range(20,len(map_data)-7,8))
                for _, ref in _refs(props[a+24:b], obj[b'CTRL']):
                    ctrl = obj[b'CTRL'][ref][b'CTRL']
                    if ctrl[16:32] != target:
                        continue
                    pname = _parameter_name(obj, ctrl[32:48])
                    data = obj[b'CURV'].get(ref,{}).get(b'CURV',b'')
                    points = tuple(struct.unpack_from('<ff',data,i) for i in range(36,len(data)-15,16))
                    if pname and points and all(math.isfinite(v) for pair in points+mapping for v in pair):
                        result[target].append(Automation(pname, prop, points, mapping))
    return result


def _parameter_name(obj, ref):
    info = obj[b'PARM'].get(ref,{}).get(b'PRMB',b'')
    if len(info) < 23:
        return ''
    length, = struct.unpack_from('<H',info,21)
    return info[23:23+length].decode('utf-8', errors='replace').strip().casefold()


def _layers(project, names, event_names, descriptors):
    obj = _records(project)
    instruments = {**obj[b'WAIT'], **obj[b'EVIT'], **obj[b'MUIT']}
    curves = _property_curves(obj)
    placements = defaultdict(dict)
    for group, field in ((b'TMLN',b'TLNB'), (b'PMLO',b'PMLB')):
        for lane in obj[group].values():
            raw = lane.get(field, b'')
            is_param = group == b'PMLO'
            owner = raw[32:48] if is_param else raw[16:32]
            if owner not in obj[b'EVNT']:
                continue
            param = ''
            if is_param:
                param = _parameter_name(obj, raw[16:32])
            for offset, ident in _refs(raw, instruments, 48 if is_param else 32):
                ranges = placements[owner].setdefault(ident, {})
                if param and offset+24 <= len(raw):
                    start, length = struct.unpack_from('<ff', raw, offset+16)
                    if math.isfinite(start) and math.isfinite(length) and length>0:
                        ranges[param] = start, start+length

    buses = {**obj[b'GBUS'], **obj[b'MBUS']}

    def samples(ident, conditions, db, pitch, ancestry, inherited_curves=(), routed=frozenset(), autopitch=()):
        if ident in ancestry or len(ancestry) > 16:
            return
        ancestry = ancestry | {ident}
        inst = instruments[ident]
        settings = inst.get(b'INST', b'')
        gain, tune, loop = struct.unpack_from('<ffi', settings,16) if len(settings)>=28 else (0,0,0)
        if not math.isfinite(gain) or not math.isfinite(tune):
            return
        automation = list(inherited_curves) + curves[ident]
        # Studio embeds its AutopitchModulator parameter and root in the V1
        # instrument descriptor. Parameter regions only govern eligibility.
        if len(settings) >= 73:
            pname = _parameter_name(obj, settings[53:69])
            root, = struct.unpack_from('<f', settings, 69)
            if pname and math.isfinite(root) and root > 0:
                autopitch += ((pname, root),)
        # Instruments route through group buses to the event master. Studio serializes
        # bus links after a variable-size descriptor, so resolve only known bus GUIDs.
        bus = next((g for _,g in _refs(settings, buses)), None)
        visited = set(routed)
        while bus is not None and bus not in visited:
            visited.add(bus)
            automation.extend(curves[bus])
            bus_data = buses[bus]
            # V1 Studio BUS records have a variable-length list of effects,
            # then a size-prefixed pair of base faders (dB and semitones).
            raw = bus_data.get(b'BUS ', b'')
            if len(raw) >= 18 and raw[-18:-16] == b'\x08\x00':
                group_gain, group_pitch = struct.unpack_from('<ff', raw, len(raw)-16)
                if math.isfinite(group_gain) and math.isfinite(group_pitch):
                    db += group_gain
                    pitch += group_pitch
            record = bus_data.get(b'GBSB', b'')
            bus = next((g for _,g in _refs(record, buses, 16)), None)
        db += gain
        pitch += tune
        if b'WAIB' in inst:
            wave_id = inst[b'WAIB'][-16:]
            raw = obj[b'WAV '].get(wave_id, {}).get(b'WAV ', b'')
            if len(raw)>=26:
                index, = struct.unpack_from('<I',raw,22)
                if index<len(names):
                    first, end = descriptors[index].loop_start, descriptors[index].loop_end
                    yield BankSample(index+1,names[index],conditions,db,pitch,loop!=0,
                                     tuple(automation),first,end,autopitch)
        elif b'EVIB' in inst:
            child = inst[b'EVIB'][16:32]
            for sub, ranges in placements.get(child, {}).items():
                merged = dict(conditions)
                for key,(lo,hi) in ranges.items():
                    if key in merged:
                        lo, hi = max(lo,merged[key][0]), min(hi,merged[key][1])
                    merged[key] = lo,hi
                if all(hi>=lo for lo,hi in merged.values()):
                    yield from samples(sub,merged,db,pitch,ancestry,automation,visited,autopitch)
        elif b'PLST' in inst:
            for _, child in _refs(inst[b'PLST'], instruments):
                yield from samples(child,conditions,db,pitch,ancestry,automation,visited,autopitch)

    events = {}
    for owner, entries in placements.items():
        if owner not in event_names:
            continue
        layers = []
        for ident, ranges in entries.items():
            layers.extend(samples(ident, ranges, 0., 0., set()))
        if layers:
            events[event_names[owner]] = layers
    return events


def _decode_wav(args, limit):
    """Bound the compressed decoder's pipe while it runs, including malformed inputs."""
    with subprocess.Popen(args, stdout=subprocess.PIPE, stderr=subprocess.DEVNULL) as process:
        try:
            deadline = time.monotonic()+25
            result = bytearray()
            with selectors.DefaultSelector() as selector:
                selector.register(process.stdout, selectors.EVENT_READ)
                while True:
                    remaining = deadline-time.monotonic()
                    if remaining <= 0 or not selector.select(remaining):
                        raise ValueError("FMOD subsong decoding timed out")
                    data = os.read(process.stdout.fileno(),65536)
                    if not data:
                        break
                    if len(result)+len(data) > limit:
                        raise ValueError("Decoded subsong exceeds its declared frame count")
                    result.extend(data)
            if process.wait(timeout=max(.01, deadline-time.monotonic())):
                raise ValueError("vgmstream could not decode this FMOD subsong")
            return result
        finally:
            if process.poll() is None:
                process.kill()


class CarBank:
    def __init__(self, path, events, descriptors):
        self.path = path
        self.events = events
        self.descriptors = descriptors

    def pcm(self, sample):
        """Decode one subsong into normalized float32 stereo/mono with no disk cache."""
        if not 1 <= sample.index <= len(self.descriptors):
            raise ValueError("Invalid FMOD subsong index")
        stream = self.descriptors[sample.index-1]
        if not 0 < stream.frames <= 16_000_000:
            raise ValueError("Subsong exceeds the in-memory playback limit")
        if stream.pcm16:
            size = stream.frames*stream.channels*2
            with self.path.open('rb') as f:
                f.seek(stream.offset)
                raw = f.read(size)
            if len(raw) != size:
                raise ValueError("Truncated PCM subsong")
            pcm = np.frombuffer(raw,dtype='<i2').reshape(stream.frames,stream.channels)
            return stream.rate, pcm.astype(np.float32) / 32768.
        cli = shutil.which('vgmstream-cli')
        if not cli:
            raise RuntimeError("vgmstream-cli is required for FMOD bank decoding")
        args = [cli, '-i', '-s', str(sample.index), '-D', '2', '-W', '1', '-p', str(self.path)]
        try:
            raw = _decode_wav(args, stream.frames*4+4096)
            with wave.open(io.BytesIO(raw), 'rb') as w:
                rate, channels, frames = w.getframerate(), w.getnchannels(), w.getnframes()
                if w.getsampwidth()!=2 or not 1<=channels<=2 or not 0<frames<=16_000_000:
                    raise ValueError("Unsupported decoded audio dimensions")
                pcm = np.frombuffer(w.readframes(frames), dtype='<i2')
                if len(pcm)!=frames*channels:
                    raise ValueError("Truncated decoded WAV")
                return rate, pcm.reshape(frames,channels).astype(np.float32)/32768.
        except (OSError, subprocess.SubprocessError, wave.Error, EOFError) as exc:
            raise ValueError(f"Could not decode FMOD subsong {sample.index}") from exc


def _shared_dirs(car_dir, library_root=None):
    paths = [Path(library_root)/'sfx'] if library_root else []
    if car_dir:
        paths.append(Path(car_dir).resolve().parent.parent/'sfx')
    home = Path.home()
    roots = [home/'.local/share/Steam', home/'.steam/steam']
    if os.environ.get('XDG_DATA_HOME'):
        roots.insert(0, Path(os.environ['XDG_DATA_HOME'])/'Steam')
    paths.extend(root/'steamapps/common/assettocorsa/content/sfx' for root in roots)
    return dict.fromkeys(path.resolve() for path in paths)


def load_common_bank(car_dir, library_root=None):
    for directory in _shared_dirs(car_dir, library_root):
        path = directory/'common.bank'
        if not path.is_file():
            continue
        guids = {key: name for key, name in _event_names(directory/'GUIDs.txt').items() if '/' in name}
        if guids:
            project, names, descriptors = _metadata(path)
            events = _layers(project, names, guids, descriptors)
            if events:
                return CarBank(path, events, descriptors)
    return None


def load_bank(car_dir):
    """Select this car's own bank and map its event GUIDs to actual sample instruments."""
    if not car_dir:
        return None
    car_dir = Path(car_dir)
    sfx = car_dir/'sfx'
    if not sfx.is_dir():
        return None
    banks = [p for p in sfx.iterdir() if p.is_file() and p.suffix.casefold()=='.bank'
             and not p.name.casefold().endswith('.strings.bank')]
    path = next((p for p in banks if p.stem.casefold()==car_dir.name.casefold()), None)
    if path is None:
        if len(banks)!=1:
            return None
        path = banks[0]
    project, names, descriptors = _metadata(path)
    manifests = [sfx/'GUIDs.txt', *(p/'GUIDs.txt' for p in _shared_dirs(car_dir))]
    event_names = {}
    for manifest in dict.fromkeys(p.resolve() for p in manifests):
        if not manifest.is_file():
            continue
        for key,name in _event_names(manifest).items():
            event_names.setdefault(key,name)
    events = _layers(project,names,event_names,descriptors)
    if not events:
        raise ValueError("Bank has no playable sample events matched by local or AC GUIDs.txt")
    return CarBank(path,events,descriptors)
