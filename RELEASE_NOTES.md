# MGS2 PCVR v0.6.5 — Valve Index controllers

A small update to v0.6.4. Everything from [v0.6.0](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.0) to [v0.6.4](https://github.com/Shiffo0/MGS2-PCVR/releases/tag/v0.6.4) is included.

## New

**Valve Index controllers** — for [#13](https://github.com/Shiffo0/MGS2-PCVR/issues/13)

On a Valve Index the game started and the head tracked, but the controllers did nothing: the mod only offered SteamVR a controller layout for Quest Touch controllers. It now offers one for the Index too.

| Quest (as in the README) | Valve Index |
|---|---|
| X / A | A (left / right) |
| Y / B | B (left / right); hold left B to recenter |
| Grip | Squeeze the controller firmly |
| Left menu button | Press the left trackpad |
| Trigger, thumbstick, thumbstick click | The same |

- This is a first version. We do not own an Index. A simulated headset accepts the new layout and Quest controllers work as before, but nobody has held an Index with it yet. If you have one, please tell us in #13 what works and what does not, and attach `logs\dg_hook.log`.
- The grip reacts to squeezing, not to closing your hand around the controller. Many actions in the mod hold the grip (Codec, peeking, zoom, two-handed grip). If the squeeze feels too heavy, tell us.
- Nothing changes for Quest and PS VR2 controllers.

## Steam Frame

Two Eye rendering on SteamVR with an NVIDIA card (fixed in v0.6.3) is confirmed by a Steam Frame user. The recommended setup on the Frame is Two Eye rendering with `vr_fov_symmetric=1` in `dg_hook.on`. With AER the right eye can show doubled edges on the Frame; there is no fix for that yet.

## MGSHDFix required

**[MGSHDFix](https://github.com/ShizCalev/MGSHDFix#installation) is required for Two Eye rendering, and also to get 4K resolution in the headset.** Install it separately. For 4K, set the resolution to **3840 × 2160** in the MGSHDFix Config Tool (in the game's `plugins` folder), and set Internal Resolution and Internal Upscaling to Default in the game's launcher. Without MGSHDFix, switch to AER with **Home → VR Rendering**.

## Installation and updating

Close the game and back up your existing mod files. Extract **MGS2-PCVR-v0.6.5.zip** into the folder containing `METAL GEAR SOLID2.exe`. Coming from v0.6.4, only `dg_hook.asi` changed; your `dg_hook.on` can stay. Keep `dg_hand_calibration.bin` and `dg_favorites.dat`.

## Known limitations

- An occasional flickering surface can still appear with Two Eye rendering. Switch to AER if it bothers you.
- Steam Frame with AER: the right eye can show doubled edges ([#10](https://github.com/Shiffo0/MGS2-PCVR/issues/10)). Use Two Eye rendering.
- Your own arm can sometimes block part of the view through the Scope or Camera.
- Plant / Raiden support is still incomplete. See the README for controls and other gameplay limitations.

## Source

The `src` folder contains the full source of the mod itself.
