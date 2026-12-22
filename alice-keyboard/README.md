# alice keyboard

66 key Alice layout keyboard. Handwired, no PCB, running QMK on an Arduino Pro Micro.

<img src="pictures/finished-keyboard.webp" width="700" alt="finished Alice layout keyboard">

## where things are

| Folder | What's in it |
| --- | --- |
| [firmware/alicehandwired](firmware/alicehandwired) | the QMK firmware |
| [plate](plate) | the switch plate file (Adobe Illustrator) and a preview picture |
| [wiring](wiring) | Pro Micro pinout and a photo of the handwiring |
| [pictures](pictures) | the finished keyboard |

## firmware

| File | What it is |
| --- | --- |
| [keymaps/default/keymap.c](firmware/alicehandwired/keymaps/default/keymap.c) | what each key types |
| [info.json](firmware/alicehandwired/info.json) | which pins the rows and columns use, and the layout |
| [config.h](firmware/alicehandwired/config.h), [rules.mk](firmware/alicehandwired/rules.mk) | extra QMK settings, all left at default |

To build it, copy the `alicehandwired` folder into `qmk_firmware/keyboards/`, then run `make alicehandwired:default`.

## plate

![plate](plate/plate-preview.png)

## wiring

The diodes go along the rows and the blue wires go down the columns to the Pro Micro.

<img src="wiring/hand-wiring.webp" width="700" alt="handwired switches and Pro Micro, seen from the back">

Pro Micro pin names:

<img src="wiring/pro-micro-pinout.png" width="450" alt="Pro Micro pinout">
