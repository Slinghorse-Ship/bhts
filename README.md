# TrueShifter v3.1-paired

**An extension of [Pawel11223/TrueShifter](https://github.com/Pawel11223/TrueShifter) for permanently assigning each TrueGear vest to one VR headset via its own nRF52840 Nano board.**

TrueShifter is a community-developed BLE bridge that translates selected bHaptics TactSuit X40 commands to TrueGear. This fork focuses on keeping two or more independent VR setups separate instead of connecting to the first nearby vest.

```text
Quest A  <->  Nano A  <->  TrueGear A
Quest B  <->  Nano B  <->  TrueGear B
```

## What's new in v3.1-paired

- Each Nano stores the specific BLE identity addresses of its own headset **and** vest in local flash.
- Each Nano has separate persistent local Bluetooth identities for the virtual X40 vest and the optional left/right sleeves.
- One-time USB enrollment is explicit: no automatic pairing with the nearest device, no output during setup, and no changing the assigned peers via BLE.
- Reconnects and ordinary reboots use the saved identities. Another headset or vest is rejected, not substituted.
- Vest operation is independent of the optional sleeves. The inherited game-controlled EMS mapping is not retuned; the unsolicited connection-time EMS test is removed.
- The same firmware is used on both Nano boards. Their individual assignments are saved locally, not compiled with private device addresses.

## Download and setup

**[Download v3.1-paired UF2 (nRF52840)](docs/firmware/V3/nrf52/trueshifter_v3.1-paired_nrf52840.uf2)**

- Target: Pro Micro / nice!nano compatible nRF52840 with the supported UF2 bootloader.
- Open the [Web Installer](https://slinghorse-ship.github.io/bhts/) for the firmware download and USB commissioning interface ([source](docs/index.html)).
- See [detailed setup and build instructions](source/V3/NRF52/README.md) for using USB enrollment, identifying stable BLE peer addresses, verifying the pairing and resetting it intentionally.

The paired firmware is experimental. It was successfully built with nRF Connect SDK v3.4.1 / Zephyr 4.4.2, and the host-side pairing policy tests passed. Real two-headset and vest interoperability, including private-address resolution and simultaneous reconnects, still requires a bench test. It is not a complete or certified implementation of all bHaptics X40 behavior. Leave EMS electrodes disconnected during commissioning and verification. Do not use unverified configurations on a person.

## Scope of X40 emulation

The inherited bridge parses the 40 motor positions, but currently uses a shared maximum intensity for active motors in its TrueGear output. It does not claim per-motor intensity fidelity, full bHaptics Player settings, independent sleeve battery reporting, device-side Audio-to-Haptics, or X40 firmware updating. See the [SenseShift motor decoder](https://github.com/senseshift/senseshift-firmware/blob/fca2e5e6dfcb38a6103161f488f718262f49efee/lib/bhaptics/senseshift/bh/encoding.hpp) for the open-source protocol reference. Those differences and hardware validation are separate from the fixed-pairing feature.

## Development candidate: X40 telemetry and Configuration (BLE)

[Download v3.1-paired-x40-dev2 UF2](docs/firmware/V3/nrf52/trueshifter_v3.1-paired-x40-dev2_nrf52840.uf2). The previous v3.1-paired UF2 remains available above.

- The X40 game connection is available only while its assigned physical vest is ready. Battery information is estimated from valid TrueGear voltage reports; an unknown sample uses a 50% compatibility placeholder, not a measured value.
- Use the web installer's **Configuration (BLE)** on a supported PC to read the Nano status and change vest vibration scale or deliberately enroll its specific headset and vest. First obtain a unique private management code from USB using `admin-key`. This separate authenticated management connection cannot send game or EMS commands. The saved headset remains the only game client.
- Initial flashing and firmware updates still use USB UF2; this is wireless configuration, not wireless compilation or flashing.
- This is a compiled, host-tested development candidate, not a physical Nano test or complete X40 emulation. Independent simultaneous per-motor intensity fidelity remains an open item. Do not put an experimental setup into service without bench verification.

## Development candidate: two vibration intensity groups (dev3)

[Download v3.1-paired-x40-dev3 UF2](docs/firmware/V3/nrf52/trueshifter_v3.1-paired-x40-dev3_nrf52840.uf2).

The direct ME01 test confirmed a stronger individual motor and three weaker adjacent motors, using two vibration-only BLE packets and no TrueGear Player. The new firmware candidate groups motors by input intensity instead of using the global maximum for every active motor. One or two distinct nonzero input levels are preserved; larger sets are approximated to two levels. The conservative 150 ms packet spacing means short effects and rapid changes do **not** have 1:1 timing. The firmware now also retains newer motor data during an in-flight send and only advances when the BLE write is accepted locally. This candidate is compiled and host-tested, not yet tested on a physical Nano. The previous two UF2 downloads remain available.

## Latest development candidate: bundled intensity groups (dev4)

[Download v3.1-paired-x40-dev4 UF2](docs/firmware/V3/nrf52/trueshifter_v3.1-paired-x40-dev4_nrf52840.uf2).

The ME01 directly accepted and played two, three, and six independent vibration tracks in a single Bluetooth characteristic write (40, 60 and 120 bytes, respectively). The dev4 candidate negotiates the vest's ATT MTU and encodes up to six distinct input intensity levels in one bounded write, with no artificial between-group delay. Larger sets use a weighted approximation to the negotiated capacity, and low MTU falls back to one shared level. Rapid updates are still coalesced with 150 ms batch spacing. This is a material advance toward X40 fidelity, not a complete or physically verified Nano/Quest implementation.

## Credits and license

This fork extends **[Pawel11223's original TrueShifter](https://github.com/Pawel11223/TrueShifter)**. The underlying bridge is based on the reverse-engineering work of the **[SenseShift](https://github.com/senseshift/)** project.

Original project: [repository and documentation](https://github.com/Pawel11223/TrueShifter) · [Discord](https://discord.com/invite/kvVzu2A9MP) · [Support the original author](https://buymeacoffee.com/weavr).

This independent community project is not affiliated with, endorsed by, certified by, or officially connected with bHaptics, TrueGear, Meta or Pico. Trademarks belong to their respective owners. Licensed under [GPL-3.0](LICENSE).
