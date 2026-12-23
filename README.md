# Xbox controllers on Nintendo Switch 2, with an ESP32-S3

An ESP32-S3 connects to an Xbox Wireless Controller over Bluetooth LE and appears to a Nintendo Switch 2 as a
wireless Pro Controller. One board per controller.

    Xbox controller --BLE--> ESP32-S3 --BLE--> Switch 2

## Status
Tested with **one board and one Switch 2**. Several boards on one console at the same time are **not tested yet**.

Works:
- Pairing, buttons and sticks
- Waking the console from sleep
- Rumble (main motors only) and pad battery level
- Reconnecting after the pad is turned off and on

Controllers tried: Xbox model 1914 and model 1708. The final firmware was not separately checked with each model.

Not included: motion controls, trigger rumble motors, PS2 pads (see below).

## Hardware
- An **ESP32-S3** board. Tested: Waveshare ESP32-S3-Zero. The status LED is set to GPIO21 (RGB order);
  change `led_init()` in `main/main.cpp` for other boards.
- The classic ESP32 does not work: the console uses a 5 ms connection interval, which needs a controller that
  accepts it.

## Build and flash
Needs [ESP-IDF](https://docs.espressif.com/projects/esp-idf/) 6.1 or later.

    cd firmware/bridge
    . ~/esp/esp-idf/export.sh
    idf.py build
    idf.py -p /dev/ttyACM0 flash

Components are downloaded on the first build.

`python3 firmware/serial_log.py 60` (needs `pyserial`) restarts the board, then prints the stored event history and
the live log.

## First use
1. Power the board. The LED shows red, green, blue, then blinks blue.
2. Put the Xbox controller in pairing mode, with other Xbox controllers off. The board remembers the first one that
   connects and ignores the others.
3. On the Switch 2, open HOME > Controllers > Change Grip/Order.

After that, turn the pad on and the board reconnects to the console, waking it if needed. When the pad is turned
off, the board leaves the console too.

## LED
| LED | Meaning |
|---|---|
| Blue, fast blink | Looking for any Xbox pad |
| Blue, slow blink | Looking for its own pad |
| Yellow | Pad connected, no console |
| Green | Pad and console connected |
| Purple blink | Pairing with a console |

## BOOT button
| Action | Effect |
|---|---|
| Tap | Wake the console. When connected: toggle detailed logging |
| Hold 3 s, release | Forget the pad |
| Hold 8 s, release | Pair with a new console |
| Tap while pairing | Cancel and return to the previous console (also happens after 2 minutes) |

While the button is held the LED turns white, then yellow (3 s), then purple (8 s).

## PS2 pads (unfinished)
`tools/ps2_bridge.py` reads a PS2 pad on a Linux PC and sends it as serial frames (mapping in `ps2_map.json`).
**The firmware cannot receive these frames yet**, so this does not control the console.

## Credits
- [espp `switch2_pro`](https://github.com/esp-cpp/espp) does the Pro Controller emulation. A patched copy is in
  `firmware/bridge/vendor/`; see its `LOCAL_PATCHES.md`.
- [ndeadly's Switch 2 controller research](https://github.com/ndeadly/switch2_controller_research), which the
  emulation builds on.
- [esp-nimble-cpp](https://github.com/h2zero/esp-nimble-cpp) for Bluetooth.

## License
MIT, see `LICENSE`. The vendored espp component keeps its own MIT notice.

This project is not affiliated with or endorsed by Nintendo, Microsoft or Sony. Use it at your own risk.
