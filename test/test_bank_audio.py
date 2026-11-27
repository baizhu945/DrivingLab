"""Compact synthetic Studio bank; the wave and GUIDs are generated in the test."""
import shutil
import struct
from pathlib import Path
from tempfile import TemporaryDirectory
import unittest
import uuid

import numpy as np

from driving_lab.audio.bank_audio import Automation, BankSample, _sample_headers, load_bank, load_common_bank


def chunk(tag, data):
    return tag + struct.pack('<I', len(data)) + data + bytes(len(data) % 2)


def listing(tag, *records):
    return chunk(b'LIST', tag + b''.join(records))


def synthetic_bank(folder, bus_faders=None, pitch_root=None):
    event, instrument, sample, parameter = [uuid.UUID(int=i).bytes_le for i in (1,2,3,4)]
    # Single PCM sample with a nonzero FSB5 data offset and an authored sub-loop.
    pcm = np.array([[0,1024],[2048,3072],[4096,5120],[6144,7168]],dtype='<i2')
    header = struct.pack('<QI2I', (4 << 34) | (1 << 7) | (1 << 5) | (8 << 1) | 1,
                         (3<<25) | (8<<1), 1, 2)
    names = struct.pack('<I',4) + b'synthetic\0'
    audio = bytes(32) + pcm.tobytes()
    fsb = (struct.pack('<4s6I', b'FSB5',1,1,len(header),len(names),len(audio),2) + bytes(32)
           + header + names + audio)
    event_list = listing(b'EVTS',listing(b'EVNT',chunk(b'EVTB',event)))
    waves = listing(b'WAVS',chunk(b'WAV ',sample + bytes(14)))
    route = b''
    bus_records = b''
    if bus_faders:
        group, master = (uuid.UUID(int=i).bytes_le for i in (92, 93))
        route = group
        def mixer_bus(record, guid, output, faders):
            return listing(record, chunk(b'GBSB' if record == b'GBUS' else b'MBSB', guid + output),
                           chunk(b'BUS ', struct.pack('<HffII', 8, *faders, 0x7fffffff, 2)))
        bus_records = (listing(b'GBSS', mixer_bus(b'GBUS', group, master, bus_faders[0])) +
                       listing(b'MBSS', mixer_bus(b'MBUS', master, bytes(16), bus_faders[1])))
    if pitch_root is not None:
        route = bytes(25) + parameter + struct.pack('<f', pitch_root) + route
    ins = listing(b'WAIS',listing(b'WAIT',chunk(b'WAIB',instrument+sample),
                                  chunk(b'INST',bytes(16)+struct.pack('<ffi',-6.,12.,-1) + route)))
    lane = listing(b'PMLS',listing(b'PMLO',chunk(b'PMLB',parameter+parameter+event+
                   struct.pack('<HH',3,24)+instrument+struct.pack('<ff',100.,400.))))
    params = listing(b'PRMS',listing(b'PARM',chunk(b'PRMB', parameter+bytes(5)+struct.pack('<H',4)+b'rpms')))
    fmt = chunk(b'FMT ',struct.pack('<II',0x50,0x46))
    def proj(offset):
        return listing(b'PROJ',chunk(b'BNKI',bytes(32)),event_list,waves,ins,lane,params,bus_records,
                       chunk(b'SNDH',struct.pack('<3I',0x80003,offset,len(fsb))))
    offset = 12 + len(fmt) + len(proj(0)) + 8
    folder.mkdir()
    file = folder/'vehicle.bank'
    file.write_bytes(chunk(b'RIFF',b'FEV '+fmt+proj(offset)+chunk(b'SND ',fsb)))
    guid = uuid.UUID(bytes_le=event)
    (folder/'GUIDs.txt').write_text(f'{{{guid}}} event:/cars/vehicle/engine_int\n')
    return file, pcm


class BankTests(unittest.TestCase):
    def test_authored_region_and_pcm(self):
        with TemporaryDirectory() as tmp:
            car = Path(tmp)/'vehicle'
            car.mkdir()
            _, expected = synthetic_bank(car/'sfx')
            bank = load_bank(car)
            layer, = bank.events['engine_int']
            self.assertEqual((layer.name,layer.ranges,layer.loop,layer.loop_start,layer.loop_end),
                             ('synthetic',{'rpms':(100.,500.)},True,1,3))
            self.assertAlmostEqual(layer.levels({})[0],10**(-6/20))
            self.assertAlmostEqual(layer.levels({})[1],2.)
            rate, output = bank.pcm(layer)
            self.assertEqual(rate,44100)
            np.testing.assert_array_equal(output,expected.astype(np.float32)/32768.)

    @unittest.skipUnless(shutil.which('vgmstream-cli'), "vgmstream is required for compressed codecs")
    def test_non_native_codec_uses_decoder_pipe(self):
        with TemporaryDirectory() as tmp:
            car = Path(tmp)/'vehicle'
            car.mkdir()
            path,_ = synthetic_bank(car/'sfx')
            raw = bytearray(path.read_bytes())
            offset = raw.index(b'FSB5')
            struct.pack_into('<I',raw,offset+24,1)  # PCM8 uses the vgmstream path.
            path.write_bytes(raw)
            bank = load_bank(car)
            rate, pcm = bank.pcm(bank.events['engine_int'][0])
            self.assertEqual(rate,44100)
            np.testing.assert_array_equal(pcm, [[-1.,-1.],[-1.,-.96875],[-1.,-.9375],[-1.,-.90625]])

    def test_missing_and_damaged_bank(self):
        with TemporaryDirectory() as tmp:
            car = Path(tmp)/'vehicle'
            car.mkdir()
            self.assertIsNone(load_bank(car))
            f,_ = synthetic_bank(car/'sfx')
            f.write_bytes(f.read_bytes()[:-36])
            with self.assertRaises(ValueError):
                load_bank(car)

    def test_pcm_subsample_cannot_overrun_next_subsong(self):
        header = struct.pack('<QQ', (20<<34)|(1<<5), (2<<34)|(1<<7))
        with self.assertRaisesRegex(ValueError,'boundary'):
            _sample_headers(header,2,0,64,True)

    def test_automation_uses_mapped_pitch_and_fade(self):
        layer = BankSample(1, '', {}, 0., 0., True,
            (Automation('rpm',1,((0,0),(1000,1)),((0,0),(1,24))),
             Automation('gas',4,((0,0),(1,.5)),())))
        gain, ratio = layer.levels({'rpm':500,'gas':1})
        self.assertEqual((gain,ratio),(.5,2.))
        self.assertTrue(layer.has_pitch_automation)


    def test_instrument_group_and_master_faders_compose(self):
        with TemporaryDirectory() as tmp:
            car = Path(tmp)/'vehicle'
            car.mkdir()
            synthetic_bank(car/'sfx', ((-8., 4.), (-13., -7.)))
            layer, = load_bank(car).events['engine_int']
            self.assertEqual(layer.gain_db, -27.)
            self.assertEqual(layer.pitch_semitones, 9.)

    def test_separate_shared_bank_in_user_library(self):
        with TemporaryDirectory() as tmp:
            root = Path(tmp)
            path, expected = synthetic_bank(root/'sfx')
            path.rename(path.with_name('common.bank'))
            guid = uuid.UUID(int=1)
            (root/'sfx/GUIDs.txt').write_text(f'{{{guid}}} event:/collisions/track/hit\n')
            shared = load_common_bank(root/'cars/vehicle', root)
            layer, = shared.events['collisions/track/hit']
            np.testing.assert_array_equal(shared.pcm(layer)[1], expected.astype(np.float32)/32768.)

    def test_autopitch_uses_declared_root_separately_from_placement(self):
        with TemporaryDirectory() as tmp:
            car = Path(tmp)/'vehicle'
            car.mkdir()
            synthetic_bank(car/'sfx', pitch_root=125.)
            layer, = load_bank(car).events['engine_int']
            self.assertEqual(layer.ranges['rpms'], (100., 500.))
            self.assertEqual(layer.autopitch, (('rpms', 125.),))
            self.assertEqual(layer.levels({'rpms': 250.})[1], 4.)
            self.assertEqual(layer.levels({'rpms': 125.})[1], 2.)
