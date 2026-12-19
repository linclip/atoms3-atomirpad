# Atomirpad — ATOMS3 Custom Firmware

Custom firmware that turns an M5Stack ATOMS3 (or ATOMS3R / ATOMS3 Lite) into a freely assignable macropad (macro keypad / one-handed keypad) for shortcuts and media control.

An ATOMS3 on its own has just one button, which is not much of a macropad. Atomirpad is meant to be used with the Atomic ToChain Base: attach your favourite Chain modules — keys, an encoder, a joystick, a knob, an 8×8 display — and assign any key, media key, mouse action or layer action to each of them. Configuration is done from a browser over WebHID and stored on the device, so changing assignments is as easy as opening the config page — no app installation and no Wi-Fi setup.

[Japanese README](README.ja.md)

![Atomirpad with Chain modules](docs/Atomirpad.jpg)

## Features

- 4 layers (toggle / momentary / cycle, with a configurable cycle limit), shown by colour: white, purple, orange, green
- Assignable actions: ordinary keys (with modifier combinations), media keys, mouse (click-and-hold for dragging, wheel), layer actions, and whole-setup rotation
- Chain Encoder push detects double-click, assignable separately from the single push
- Chain Joystick can switch to mouse-move mode per layer (tilt moves the pointer, push is the left click)
- Tilting the Chain Joystick diagonally fires both assigned directions at once (for diagonal movement with WASD or arrow keys); the face's gaze also looks diagonally
- Chain Angle can take a role: brightness master dimmer or layer select knob
- Modules are identified by their hardware UID, so assignments follow a module wherever it is plugged in (up to 16 modules)
- Display modules (Chain RGB / Chain Mono) show the layer number and an 8×8 face in the layer colour
- The ATOMS3 screen shows the layer, connected modules and the last action — or a Stack-chan-style face that reacts to your input (four face modes, from off to always-on)
- Whole-setup rotation in 90° steps: body screen, module displays, Joystick directions and the Angle layer knob rotate together, from the config page or an assigned key
- Layer names (up to 16 characters) shown on the body screen
- Works out of the box with factory-default assignments; the config page switches between Japanese and English

## Orientation

The standard placement is the body with the **USB connector on the left**. The body screen orientation and each module's orientation setting (0° / 90° / 180° / 270°) are specified as rotations relative to this standard placement, and changing them on the config page previews the result on the hardware immediately.

## Requirements

- M5Stack ATOMS3, ATOMS3R or ATOMS3 Lite
- Atomic ToChain Base
- Chain modules of your choice (Chain Key / Chain Encoder / Chain Joystick / Chain Angle / Chain RGB / Chain Mono)
- Chrome or Edge (WebHID is required)
- USB cable

## Installation

Flash it with M5Burner: search for "Atomirpad" in the firmware list. The same firmware runs on the ATOMS3, ATOMS3 Lite and ATOMS3R (the board is detected at startup). Note that writing with M5Burner resets the stored settings; updating with PlatformIO keeps them.

From a development environment, build and flash it as a PlatformIO project (see platformio.ini; the `atoms3` environment covers all three boards).

If an upload does not start, put the device into download mode: hold the reset button on the side of the body for about 2 seconds, until the green LED inside lights up, then release it and upload in that state. The Lite works the same way.

## Configuration

Open the config page in Chrome / Edge and choose the device from "Connect" (it appears as "TinyUSB HID" in the list; the page checks that it really is an Atomirpad before doing anything).

- Hosted page: https://linclip.github.io/atoms3-atomirpad/
- Or download index.html from this repository and open it

Factory-default assignments (layer 1 / layer 2), so the pad is usable before any configuration:

| Control | Layer 1 | Layer 2 |
|---|---|---|
| Body button (BtnA) | Play/Pause | Mute |
| Chain Key | C, D, E… in chain order | — |
| Chain Encoder turn | Ctrl+Tab / Ctrl+Shift+Tab | Volume + / − |
| Chain Encoder push | Next layer (cycle) | Next layer (cycle) |
| Chain Joystick tilt | PgUp / PgDn / Alt+← / Alt+→ | Brightness + / −, Previous / Next track |
| Chain Joystick push | Go to layer 2 | Back to layer 1 |

Holding BtnA for 2 seconds re-scans the chain (for modules plugged in after boot); this is a system gesture and cannot be assigned.

## Notes

- Chain Mono support is implemented but not yet verified on real hardware. The ATOMS3R runs the same binary as the ATOMS3 / Lite, with the board differences absorbed by M5Unified (verified on real hardware).
- Unit Puzzle is not supported.
- Symbol keys are sent as US-layout codes, so what they type follows the host PC's keyboard layout setting.
- Display brightness and whole-setup orientation apply and save immediately from the config page; other settings are saved with the "Write to device" button (orientation and brightness changes preview live before writing).

## License

MIT
