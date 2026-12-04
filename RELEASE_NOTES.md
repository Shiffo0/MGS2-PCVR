# MGS2 PCVR v0.6.4 — Scope and Camera in the hand, longer reach

An update to v0.6.3. Everything from [v0.6.0](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.0) to [v0.6.3](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.3) is included: Two Eye rendering by default, the Mono view fixes, the `vr_fov_symmetric=1` setting for the Steam Frame, and Two Eye rendering on SteamVR with an NVIDIA graphics card.

## New

**Scope and Camera**

- Raiden's Scope is now held the right way up.
- Your hand closes around the Scope and the Camera, and keeps that grip while you hold them.
- The viewfinder opens more easily: the eyepiece may be a little further from your eye and a little more off to the side when you raise it, and it stays open more easily while you look through it.

**Longer reach with free hands**

With no weapon in your hands, your arms follow further when you stretch them out. Before, both hands stopped short of a full stretch.

## New file

The ZIP contains one new file, `mgs2_optics.pose`. It holds the hand positions for the Scope and the Camera and belongs next to `METAL GEAR SOLID2.exe`, like `dg_hook.asi`. Without it the Scope and Camera still work, with a plainer hand position.

## MGSHDFix required

**[MGSHDFix](https://github.com/ShizCalev/MGSHDFix#installation) is required for Two Eye rendering, and also to get 4K resolution in the headset.** Install it separately. For 4K, set the resolution to **3840 × 2160** in the MGSHDFix Config Tool (in the game's `plugins` folder), and set Internal Resolution and Internal Upscaling to Default in the game's launcher. Without MGSHDFix, switch to AER with **Home → VR Rendering**.

## Installation and updating

Close the game and back up your existing mod files. Extract **MGS2-PCVR-v0.6.4.zip** into the folder containing `METAL GEAR SOLID2.exe`. Coming from v0.6.0 to v0.6.3, `dg_hook.asi` changed and `mgs2_optics.pose` is new; your `dg_hook.on` can stay. Keep `dg_hand_calibration.bin` and `dg_favorites.dat`.

## Known limitations

- An occasional flickering surface can still appear with Two Eye rendering. Switch to AER if it bothers you.
- Steam Frame: distorted stereo in the right eye with AER is still open ([#10](https://github.com/Shiffo0/MGS2-PCVR/issues/10)).
- Your own arm can sometimes block part of the view through the Scope or Camera.
- Plant / Raiden support is still incomplete. See the README for controls and other gameplay limitations.

## Source

The `src` folder contains the full source of the mod itself.
