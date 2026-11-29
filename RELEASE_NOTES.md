# MGS2 PCVR v0.6.3 — Two Eye rendering on SteamVR with NVIDIA

A small update to v0.6.2. Everything from [v0.6.0](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.0), [v0.6.1](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.1) and [v0.6.2](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.2) is included.

## Fixed

**VR Rendering stuck on WAITING on SteamVR with an NVIDIA graphics card** — found through [#10](https://github.com/Shiffo0/MGS2-PCVR/issues/10)

Two Eye rendering never started in this combination: the Home panel said WAITING and the headset kept showing AER. When SteamVR starts the session, the NVIDIA driver creates two measurement counters on the game's graphics device. The mod took that for a measurement by the game that its extra draws could disturb, and held Two Eye rendering back for the whole session. Counters created by the driver are now left alone.

- This has been checked at the desk and in the simulator, not yet on SteamVR itself. If VR Rendering still says WAITING for you with MGSHDFix installed, please attach `logs\dg_hook.log` to an issue.
- Nothing changes on setups where Two Eye rendering already worked.

## Steam Frame

- `vr_fov_symmetric=1` (added in v0.6.2) is confirmed by a Steam Frame user: the zoom while turning the head is gone in Mono and Stereo view. To use it, close the game, add the line `vr_fov_symmetric=1` to `dg_hook.on`, and start again.
- Distorted stereo in the right eye with AER is still open ([#10](https://github.com/Shiffo0/MGS2-PCVR/issues/10)). With this release Two Eye rendering should start on the Frame, and it does not alternate the eyes the way AER does, so please try it.

## Better problem reports

The log line `second_eye: no frame started in this window` now also names the safety check that stopped the draws.

## MGSHDFix required

**[MGSHDFix](https://github.com/ShizCalev/MGSHDFix#installation) is required for Two Eye rendering, and also to get 4K resolution in the headset.** Install it separately. For 4K, set the resolution to **3840 × 2160** in the MGSHDFix Config Tool (in the game's `plugins` folder), and set Internal Resolution and Internal Upscaling to Default in the game's launcher. Without MGSHDFix, switch to AER with **Home → VR Rendering**.

## Installation and updating

Close the game and back up your existing mod files. Extract **MGS2-PCVR-v0.6.3.zip** into the folder containing `METAL GEAR SOLID2.exe`. Coming from v0.6.0, v0.6.1 or v0.6.2, only `dg_hook.asi` changed; your `dg_hook.on` can stay. Keep `dg_hand_calibration.bin` and `dg_favorites.dat`.

## Known limitations

- An occasional flickering surface can still appear with Two Eye rendering. Switch to AER if it bothers you.
- Steam Frame: distorted stereo in the right eye with AER is still open ([#10](https://github.com/Shiffo0/MGS2-PCVR/issues/10)).
- Plant / Raiden support is still incomplete. See the README for controls and other gameplay limitations.

## Source

The `src` folder contains the full source of the mod itself. It contains no Metal Gear Solid 2 source code and no game assets.
