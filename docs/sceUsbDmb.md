# sceUsbDmb: the T-DMB tuner

The PSP's Korean T-DMB tuner (a USB accessory) is driven by `flash0:/kd/usbdmb.prx`
(`sceUSBDmb_Driver`, library `sceUsbDmb`). The one known user is the T-DMB app `NPHW00011`. PPSSPP
emulates the tuner in `Core/HLE/sceUsbDmb.cpp`, and the "broadcast" it receives comes from
`Core/HW/TDmb.cpp`: two ensembles of two TV channels each, every channel showing a generated test
pattern, and one of four radio stations, each playing a tune.

What follows comes from disassembling `usbdmb.prx` and the app with `--re-module`. Nothing here has
been checked against the real tuner.

## Getting the app to the tuner

- The app loads the driver with `sceUtilityLoadModule(0x2FF)` and the codecs with 0x3FF
  (AVCBASELINE), 0x300 (AVCODEC), 0x303 (MPEG) and 0x305 (VAUDIO). It loads `libfont.prx` with
  `sceKernelLoadModuleBufferMs` (ModuleMgrForUser 0x1196472E, the same as
  `sceKernelLoadModuleBufferUsbWlan`), so that function has to exist before it gets anywhere.
- It starts the bus and driver with `sceUsbStart("USBDmbDriver")`, then waits for the tuner. It
  treats it as present while `sceUsbGetState() & 0x10` is clear and `sceUsbAccGetAuthStat()` is not
  negative.

## Functions

NIDs are those of the 6.60 driver. All return 0 or a negative error.

| NID | Name | Arguments | What it does |
|---|---|---|---|
| `247DA6B0` | `sceUsbDmbConstruct` | `mode, freqKHz, subChId, type, dataCb, otherCb` | Tunes and starts delivering. Mode 1 is the data of the sub-channel `subChId`; any other mode delivers the FIC. `type` is 1 for TV and 0 for radio. `dataCb` is notified once per filled buffer, with the number of filled buffers waiting as its argument. |
| `48FC3564` | `sceUsbDmbDestruct` | | Stops delivery. |
| `D40F38FC` | `sceUsbDmbPutPacketBuffer` | `list` | Queues a linked list of empty buffers. |
| `9E658527` | `sceUsbDmbGetPacketBuffer` | `u32 *list` | Takes all filled buffers as one linked list, and returns how many there are. |
| `5E5E8E1F` | `sceUsbDmbGetFirmwareVersion` | `u16 *version` | USB command 0x09. The emulated tuner reports 0x0105 (1.05). |
| `62EBF14A` | `sceUsbDmbGetSignalInfo` | `buf, size` | USB command 0xFD: 26 bytes of reception status, see below. |

The app uses only those six. The other exports are registered as unimplemented. The ones that send
a USB command (the byte at offset 2 of the request) are:

| NID | Command |
|---|---|
| `9E84294B` | 0x03 |
| `7AC04917` | 0x04 |
| `A3A3E9A5` | 0x05 |
| `04BE645D` | 0x06 |
| `B354DB59` | 0x07 |
| `89A28C61` | 0x08 |
| `9858B28F` | 0xF3 |
| `F5E1D17A` | 0xF4 |
| `D3DBD48B` | 0xF9 |
| `19B8E864` | 0xFA |
| `A7D6F145` | 0xFB |
| `49C720C7` | 0xFC |
| `1127DF8E` | 0xFE |

`A578EA4F`, `3F8DBB02`, `5D17EDA7`, `4FA5500C`, `74151936`, `1806F585` and `A0B31495` send no
command that could be identified: they work on the driver's own state (event flags, its buffer
lists). `D1345A20`
programs the clock generator.

### Errors

| Code | Name in PPSSPP | When |
|---|---|---|
| `0x80244102` | `SCE_ERROR_USBDMB_NOT_STARTED` | The driver isn't started. |
| `0x80244103` | `SCE_ERROR_USBDMB_NOT_CONNECTED` | No tuner is attached. |
| `0x80244104` | `SCE_ERROR_USBDMB_INVALID_CALLBACK` | A callback argument isn't a callback. |
| `0x80244106` | `SCE_ERROR_USBDMB_NOT_CONSTRUCTED` | Destruct without Construct. |
| `0x80244107` | `SCE_ERROR_USBDMB_INVALID_POINTER` | A pointer the driver can't use, mostly from user mode. |

The driver also returns `0x8024410D`, from `4FA5500C`. What that error means is unknown.

### Buffers

The app allocates the buffers and hands them over with `sceUsbDmbPutPacketBuffer`. Each one:

| Offset | Size | |
|---|---|---|
| 0x00 | 4 | Next buffer in the list, 0 at the end. |
| 0x04 | 4 | Flags. Bit 0 is set on the first buffer filled after data was dropped because no buffer was free. |
| 0x08 | 8 | Copied from the USB transfer. The emulation writes 0. |
| 0x10 | 0x200 | The data. |

## What the tuner delivers

### Scanning: the FIC

To scan, the app constructs in mode 2 for each frequency of the Korean band plan (channels 7A to
13C, in kHz) and collects FIC data. Every buffer has to start with a FIC frame, and its first byte
has to be 0x05 (FIG 0/0's header). The app takes `FIBs × 30` bytes from each buffer, where the FIB
count is 12 in transmission mode I, so the FIBs come without their CRCs. After 21 buffers it moves to the next
frequency. From the FIGs (ETSI EN 300 401) it takes:

- 0/0: the ensemble.
- 0/1: the sub-channels. PPSSPP sends long form, EEP 3-A, 408 CUs for TV and 144 for radio.
- 0/2: the services and their sub-channels. A TV service is a data component with DSCTy 24
  (MPEG-2 TS). A radio service is an audio component (TMId 0) with ASCTy 0.
- 1/0 and 1/1: the ensemble and service labels.

The app then lists the services as channels, and remembers each channel's frequency and sub-channel.

### Watching: the transport stream

To play a channel, the app constructs in mode 1 with the channel's frequency, its sub-channel ID and
type 1. The buffers then carry a plain MPEG-2 transport stream in 188-byte packets. They aren't
aligned to the 512-byte buffers. The stream has the layout of ETSI TS 102 428:

- **PAT and PMT.** The PMT carries an IOD descriptor (0x1D) whose InitialObjectDescriptor points at
  the object descriptor stream. Each ES has an SL descriptor (0x1E) giving its ES_ID.
- **The object descriptor stream** (stream_type 0x13) is in sections with table_id 0x05. It holds
  an ObjectDescriptorUpdate with one ObjectDescriptor per stream:
  - video: OTI 0x21 (H.264), streamType 4, with the AVCDecoderConfigurationRecord as decoder
    specific info;
  - audio: OTI 0x40, streamType 5, with an AudioSpecificConfig for ER BSAC (object type 22).
- **Video and audio** (stream_type 0x12) are SL packets inside PES packets with stream_id 0xFA. Their
  SL headers carry the AU start and end flags, the random access flag and a 33-bit 90 kHz CTS.

The app's demuxer is derived from GPAC. Its video player decodes with the firmware's `mpeg.prx`
NAL interface, `sceMpegGetAvcNalAu`, and three details matter for that:

- The SPS and PPS are copied from the decoder config with fixed sizes, 9 and 5 bytes.
- Every video AU must carry its NAL units with 4-byte big-endian lengths (as the avcC declares), not
  Annex B start codes. Its first unit must be an IDR. The structure the app passes to
  `sceMpegGetAvcNalAu` is:

  | Offset | |
  |---|---|
  | 0x00 / 0x04 | SPS pointer and size |
  | 0x08 / 0x0C | PPS pointer and size |
  | 0x10 | Size of a NAL length field: 1, 2 or 4. Anything else gives 0x806101FE. |
  | 0x14 / 0x18 | NAL data pointer and size. A length that runs past the end gives 0x80618007. |
  | 0x1C | Bit 0: send the SPS first. Bit 1: send the PPS first. |

- The channel kind sets which audio decoder runs. For TV it is the app's own ER BSAC decoder,
  which wants a 5-byte AudioSpecificConfig: 24, 44.1 or 48 kHz, one or two channels,
  1024-sample frames, epConfig 0. It also checks that each AU starts with `frame_length` (11 bits,
  in bytes) equal to the AU's size.

**The audio is not optional.** About once a second the app checks whether its decoded audio
frame count moved. If it hasn't, a "no data" counter rises. At 11 the signal level drops to 0:
the "no signal" icon appears and the screen goes back to the "searching for channels" message,
even while video decodes. PPSSPP therefore sends silent BSAC frames: `base_band` 1 (the decoder
refuses 0), `max_sfb` 0, the rest zero.

The app logs those counters to stdout once a second, for example:

```
[Reader]stat=0x0, mode=1, fcnt=33499, NoData=0, A=6281(6416), V=1999(2145), L=6
```

`A` and `V` are the audio and video AUs decoded (and received, in brackets), and `L` is the signal
level, 0 to 6.

### Listening: the radio

To play a radio station, the app constructs in mode 1 with type 0. The buffers then carry the
sub-channel's bytes as they are: DAB audio frames (MPEG-1 Layer II) one after another, with no
transport stream around them, and not aligned to the buffers.

- The app looks for `FF FC` (MPEG-1, Layer II, with a CRC), and takes all the bytes from one to the
  next as a frame. A frame can't be over 1440 bytes, and one that has `FF FC` in its data gets cut
  in two. The app doesn't see an `FF FC` split between two buffers.
- It decodes the frames with its own decoder (an old FFmpeg's) and plays them at 48 kHz, 1152 stereo
  samples at a time.
- It reads the programme associated data from the end of each frame: the F-PAD in the last two
  bytes, then, backwards from the seventh last, the X-PAD. PPSSPP sends zeros, which mean none.

The channel search asks for the Seoul area (6 frequencies) or the whole country (21). PPSSPP's
ensembles are on ones that are in both. The app saves what it found in
`PSP/APP/NPHW00011/DATAFILE/dmb.dat`, so it has to search again to see a station that's been added.

### Signal info

`sceUsbDmbGetSignalInfo` fills 26 bytes. Multi-byte fields are big-endian.

| Bytes | |
|---|---|
| 7–9 | Number of bits the BER is counted over. |
| 11–13 | Bit errors. |
| 18–21 | A noise figure, smaller is better. The app shows about 23 dB SNR for 50, and 9 dB past 90000. |
| 23–25 | AGC gains. The app's RSSI is 26 minus a weighted sum of them. |

When there's no data problem, the app turns RSSI and BER into the 0–6 signal level.

## The generated broadcast

| Frequency | Ensemble | Channel | Sub-channel | Pattern or tune |
|---|---|---|---|---|
| 181280 kHz (8A) | PPSSPP DMB A | PPSSPP TV 1 | 1 | Colour bars |
| | | PPSSPP TV 2 | 2 | Grey ramp over a hue ramp |
| 205280 kHz (12A) | PPSSPP DMB B | PPSSPP TV 3 | 1 | Checkerboard |
| | | PPSSPP TV 4 | 2 | Rainbow |
| 183008 kHz (8B) | PPSSPP DAB | PPSSPP Radio 1 | 1 | A scale |
| | | PPSSPP Radio 2 | 2 | Ode to Joy |
| | | PPSSPP Radio 3 | 3 | Twinkle, Twinkle, Little Star |
| | | PPSSPP Radio 4 | 4 | Frère Jacques |

Every TV pattern also shows the channel number, an MM:SS clock and a moving square. The video is
320×240 at 15 fps, with an IDR picture every second. A small H.264 encoder (baseline, CAVLC) codes
it. Macroblocks that intra prediction reproduces exactly cost a few bits, the rest are I_PCM, and P
pictures skip whatever didn't change. The `TDmb` unit test decodes the output with FFmpeg and checks
it pixel for pixel.

The radio frames are 192 kbit/s, 576 bytes each. Layer II codes the sound in 32 subbands of 750 Hz, so
a low note is a sine wave in the samples of the first one, and the encoder needs no filter bank. The
notes stay within an octave or so above 196 Hz, where little of them leaks into the next subband.
The samples use only the middle of their range, which keeps `FF FC` out of the data.
