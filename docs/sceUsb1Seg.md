# sceUsb1Seg: the 1seg tuner

The PSP's Japanese 1seg (ISDB-T) tuner, a USB accessory, is driven by `flash0:/kd/usb1seg.prx`
(`sceUSB1Seg_Driver`, library `sceUsb1Seg`). Its user is the 1Seg app built into the XMB. PPSSPP
emulates the tuner in `Core/HLE/sceUsb1Seg.cpp`, and the "broadcast" it receives (four channels,
each showing a generated test pattern) comes from `Core/HW/OneSeg.cpp`.

What follows comes from disassembling the 6.61 firmware's `usb1seg.prx` and 1Seg app modules with
`--re-module`, and from running the app. Nothing here has been checked against the real tuner. The
Korean tuner is similar, see [sceUsbDmb.md](sceUsbDmb.md).

## Getting the app to the tuner

The app can't be launched on its own. Boot the XMB of a firmware dump by running
`flash0:/vsh/module/vshmain.prx`, and open 1Seg in the Extras column. It is made of these modules
in `flash0:/vsh/module/`:

| Module | Role |
|---|---|
| `oneseg_plugin` | The user interface. Starts USB. |
| `oneseg_core` | Talks to the tuner, decrypts the packets, and decodes the video and audio. |
| `oneseg_sdk`, `oneseg_sdkcore` | The broadcast tables, the channel list, the clock. |
| `oneseg_sal`, `oneseg_hal_toolbox` | Support libraries. |

- The plugin starts the driver with `sceUsbStart("USB1SegDriver")`, and PPSSPP counts the tuner as
  plugged in from then on. The real `usb1seg.prx` loads as a fake module, so the app's calls go to
  our functions.
- The core takes the tuner as present when `sceUsbGetState() & 0xF` is 2 (cable connected) and
  `sceUsbAccGetAuthStat()` is not negative. It then calls `sceUsb1SegGetModule` and
  `sceUsb1SegGetFirmVer`.
- The video goes through the firmware's own `sceMpeg`, whose `sceMpegGetAvcEsAu` and
  `sceMpegAvcDecodeDetail2` our HLE doesn't implement. Headless puts every library on HLE when it
  boots a bare PRX, so there the app needs `--disable-hle=16` (sceMpeg) to decode any video.

The app keeps its channel lists and settings in `ms0:/PSP/APP/1SEG`. To repeat a first launch, use
another memory stick or move that folder away.

## Functions

NIDs are those of the 6.60 driver. All return 0 or a negative error, except as noted. A command is
the byte at offset 2 of the USB request. These are the ones the app uses:

| NID | Name | Arguments | Command | What it does |
|---|---|---|---|---|
| `4B8C03AA` | `sceUsb1SegConstruct` | `channel, encKey, dataCb, otherCb` | | Tunes to a physical UHF channel (13 to 62) and starts delivering. `encKey` is 17 bytes, see [Encryption](#encryption). `dataCb` is notified once per filled buffer, with the number of filled buffers waiting as its argument. |
| `C7AA1922` | `sceUsb1SegDestruct` | | | Stops delivery. |
| `56B86184` | `sceUsb1SegPutPacketBuffer` | `list` | | Queues a linked list of empty buffers. |
| `669FC183` | `sceUsb1SegGetPacketBuffer` | `u32 *list` | | Takes all filled buffers as one linked list, and returns how many there are. |
| `160E316E` | `sceUsb1SegScanCh` | `u64 *channels` | 0x04 | Sweeps the band. Sets bit (channel − 1) for each channel with a signal. |
| `7E86A44C` | `sceUsb1SegGetModule` | `u8 *module` | 0x08 | The type of tuner module. The emulated tuner reports 3. |
| `6B12C11E` | `sceUsb1SegGetFirmVer` | `u8 version[2]` | 0x0A | The tuner's firmware version. The emulated tuner reports 1, 0. |
| `504E176E` | `sceUsb1SegGetDebug` | `buf, size` | 0xFF | Reception status, see [below](#reception-status). |
| `CE74BB4B` | `sceUsb1SegInitTuner` | | 0x05 | |
| `795EBEB0` | `sceUsb1SegSetBPER` | `u8 value` | 0xFC | Sets the period the bit errors are counted over. |
| `00CC60F7` | | | | Turns on the clock generator's output for the tuner. Sends no command. |

The other exports are registered as unimplemented. The ones that send a command are:

| NID | Name | Command |
|---|---|---|
| `FDA28236` | `sceUsb1SegChangeCh` | 0x03 |
| `F3B241E5` | `sceUsb1SegSetEncKey` | 0x09 |
| `D3ED2AFE` | | 0xF3 |
| `57475AF7` | | 0xF4 |
| `19C78CCA` | `sceUsb1SegEEPROMParamRead` | 0xF5 |
| `FB44E917` | `sceUsb1SegEEPROMParamWrite` | 0xF6 |
| `FF2F5FA7` | `sceUsb1SegEEPROMParamChange` | 0xF7 |
| `7A19BF9A` | `sceUsb1SegSetDebug` | 0xF9 |
| `AF3E6BDE` | `sceUsb1SegGetReg` | 0xFA |
| `09201C1C` | `sceUsb1SegSetReg` | 0xFB |
| `A9498C6C` | `sceUsb1SegSetAntenna` | 0xFD |
| `2BDB98AE` | `sceUsb1SegSetPwm` | 0xFE |

`F565757F` (`sceUsb1SegGetPacketBufferBlocking`), `0F4BA650` (`sceUsb1SegEEPROMUpdate`),
`FF784FF5`, `10621E6B`, `09F9D06D`, `49FAA242` and `AA2BE2BD` send no command that could be
identified. Most of them work on the driver's own state (event flags, its buffer lists).

### Errors

| Code | Name in PPSSPP | When |
|---|---|---|
| `0x80244502` | `SCE_ERROR_USB1SEG_NOT_STARTED` | The driver isn't started. |
| `0x80244503` | `SCE_ERROR_USB1SEG_NOT_CONNECTED` | No tuner is attached. |
| `0x80244504` | `SCE_ERROR_USB1SEG_INVALID_CALLBACK` | A callback argument isn't a callback. |
| `0x80244505` | `SCE_ERROR_USB1SEG_INVALID_ARGUMENT` | The channel isn't 13 to 62, or the key index isn't below 64. |
| `0x80244507` | `SCE_ERROR_USB1SEG_INVALID_POINTER` | A pointer the driver can't use, mostly from user mode. |

The driver has more that PPSSPP doesn't return: 0x80244501, 0x80244506, 0x80244509 (which
`sceUsb1SegConstruct` can return after waiting for the tuner), 0x8024450C, 0x8024450D and
0x80244588.

### Buffers

The app allocates the buffers and hands them over with `sceUsb1SegPutPacketBuffer`. Each one holds
one packet:

| Offset | Size | |
|---|---|---|
| 0x00 | 4 | Next buffer in the list, 0 at the end. |
| 0x04 | 4 | Flags. Bit 0 is set on the first buffer filled after packets were dropped because no buffer was free. The emulation always writes 0. |
| 0x08 | 8 | `sceKernelGetSystemTimeWide()` when the packet arrived. |
| 0x10 | 0xC0 | The packet, encrypted: 188 bytes of transport stream and 4 more bytes, which the app takes as a reception error if they aren't 0. |

Two details here break the app in ways that don't point at the buffers:

- **Construct drops all the buffers the driver holds.** The app queues the same ones again after
  every Construct. Keeping the old list links it into a loop, and the app's `SceOneSegMan` thread
  then spins on it, which stops the graphics thread too.
- **The arrival time has to be right.** The app's clock is the last TOT (the broadcast's time table)
  plus the time since it arrived, measured from this field. With 0 here, the app's clock is off by
  hours and its dates by decades.

## Encryption

Packets are encrypted over USB with AES-128:

- The app picks a 16-byte session key, and one of the 64 entries of a key table. `encKey` is the
  index of the entry (1 byte), then the session key encrypted with that entry (16 bytes).
- The tuner, which has the same table, decrypts the session key. It encrypts each 192-byte packet
  with it in CBC mode. The IV is the session key itself to begin with, and the chain runs on from
  packet to packet until the next Construct.

**The table's keys are not in PPSSPP, and must not be added.** `sceUsb1SegConstruct` reads the entry
it needs from the loaded `oneseg_core`, at an offset that depends on the firmware: 0x6C648 from the
start of the text in 6.61. Entry 0 of the table is all zeros. If PPSSPP finds something else there,
it logs an error and the app can't decrypt the stream.

## Reception status

`oneseg_core` asks for the reception status with `sceUsb1SegGetDebug`, but only if the tuner module
is type 2 (15 bytes) or type 3 (18 bytes). With any other type it never sees a signal. For type 3,
with multi-byte fields big-endian:

| Bytes | |
|---|---|
| 3 | Sync state. 8 and 9 are a lock, 9 also has a transport stream. |
| 5–7 | The TMCC (transmission parameters). |
| 8–10, 11–12 | Bit error counts. |
| 13–14 | Raw C/N, smaller is better. A table in `oneseg_core` turns it into 0 to 40 dB. |

Type 2 reports a lock as 0xA. Type 3 also needs fewer than 21 packets with errors for the app to
accept the lock. The emulated tuner reports state 9, no bit errors and a C/N of 0x03E0 (about 25.6
dB) on a channel that's on air, and all zeros elsewhere.

## What the app needs from the broadcast

### Scanning

The app calls `sceUsb1SegScanCh`, then tunes to each channel it reported for about a second and
reads the tables to get the station's name and IDs. A channel with nothing on air must deliver
nothing, not even null packets. The app can also fill in a list from its own presets for a region,
without scanning, but those don't match the channels PPSSPP generates.

### The tables

The stream is laid out as ARIB STD-B10 and TR-B14 have it:

| Table | PID | |
|---|---|---|
| PAT | 0x0000 | |
| NIT | 0x0010 | The network, the remote control key, the 1seg service (partial reception descriptor) and the frequency. |
| SDT | 0x0011 | The service's name. Says that there is an EIT. |
| TOT | 0x0014 | The time, in JST. |
| BIT | 0x0024 | One broadcaster, no descriptors. |
| L-EIT | 0x0027 | The present and following programme, for the programme guide. |
| PMT | 0x1FC8 + (service ID & 7) | The app computes this PID from the service ID, whatever the PAT says. |

The app's timeouts for them, by table ID:

| Table | Timeout |
|---|---|
| PMT (0x02) | 200 ms |
| NIT (0x40) | 1 s |
| SDT (0x42) | 2 s |
| EIT (0x4E) | 1 s |
| TOT (0x73) | 5 s |
| BIT (0xC4) | 1 s |

PPSSPP sends all of them every 5 frames, three times a second. That's longer than the PMT's timeout,
and whether this matters hasn't been checked.

Sections have to be padded to whole packets with 0xFF stuffing, not with an adaptation field, which
the app's demuxer doesn't expect on a table's PID.

### Video and audio

| PID | |
|---|---|
| 0x0181 | H.264 (stream_type 0x1B) in PES packets, with Annex B start codes: an access unit delimiter, then the SPS and PPS on an IDR picture. Baseline level 1.2, with the frame rate in the VUI. |
| 0x0183 | AAC LC (stream_type 0x0F) in PES packets, with MPEG-2 ADTS headers (`FF F8` or `FF F9`: the XMB's player skips MPEG-4 ones). PPSSPP sends silence: stereo, 24 kHz. |
| 0x01FF | The PCR, on a PID of its own. |

The PCR and PTS carry on from one Construct to the next, as a real broadcast's would: the app
retunes to the same channel now and then, and the clock mustn't go back.

## Recording

The app encrypts its recordings with MagicGate, for which it calls `sceVshBridge`, which calls
`sceMgVideo_driver` (`mgvideo.prx`) and through that the Memory Stick's authentication. PPSSPP
emulates `sceMgVideo_driver` in `Core/HLE/sceMgVideo.cpp`: it accepts everything and doesn't encrypt
anything. Recordings appear in the XMB's Video column.

| File in `MPE_ROOT` | |
|---|---|
| `%08X.MSF` | The EKB (a MagicGate key block), with the magic `EKB2`. 0x4C to 0x4000 bytes. |
| `100AET01/MLST1%02d%X.MSF` | The list of licences, with the magic `MLST`. 0x3EB0 bytes. |
| `100AET01/TAQ%05d.MGL` | A recording's licence, with the magic `LICS`. 0x11 to 0x1240 bytes. |
| `100AET01/TAQ%05d.ETS` | The recording itself. |
| `100AET01/TAQ%05d.ETH` | Its thumbnail. |
| `100AET01/TAQ%05d.TSQ` | Its list of sequences. |
| `100AET01/TAQ%05d.TEP` | Its list of IDR pictures. |

There are also `.MTD` and `.TPG` files for each recording. The EKB's version number is also in the
list and the licences, and has to be the same in all of them.

An `.ETS` file is made of blocks of 0x1800 bytes: a 0xA0-byte header, which looks like a null packet
to a demuxer, and 0x1760 bytes of encrypted data. Inside are 192-byte packets, 4 zero bytes and a
transport stream packet each. As PPSSPP doesn't encrypt, ffmpeg and players based on it can open the
file as it is. A real PSP can't play it.

## The generated broadcast

| UHF channel | Remote key | Name | Network ID | Service ID | Pattern |
|---|---|---|---|---|---|
| 21 | 1 | PPSSPP 1seg 1 | 0x7C01 | 0x0381 | Colour bars |
| 24 | 2 | PPSSPP 1seg 2 | 0x7C02 | 0x0581 | Grey ramp over a hue ramp |
| 27 | 3 | PPSSPP 1seg 3 | 0x7C03 | 0x0781 | Checkerboard |
| 30 | 4 | PPSSPP 1seg 4 | 0x7C04 | 0x0981 | Rainbow |

The pictures and the H.264 encoder are the T-DMB tuner's: 320×240 at 15 fps, with an IDR picture
every second, see [sceUsbDmb.md](sceUsbDmb.md#the-generated-broadcast). The clock in the picture
counts from when the app tuned in. The TOT carries the real time, and the programme guide has a
one-hour programme called "Test pattern N" every hour.

Every 2 ms the tuner delivers up to four packets that are due, or a null packet if there are none. A
savestate doesn't hold the stream: loading one starts it again.
