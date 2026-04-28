# DM CAN HAT Test

Direct SocketCAN test for Damiao/DM motors using the CAN frame layout from
`cove-controls/src/damiao_driver`.

First find which CAN channel has the motor bus connected:

```bash
cd /home/terralabscove/dm-canhat-test
./dm_canhat_test.py --both --duration 2
```

Enable motors and read feedback without commanding motion:

```bash
./dm_canhat_test.py --channel can0 --enable --duration 5
```

Use `can1` instead if the scan found feedback there. Add `--disable-on-exit`
when you want the script to disable the motors before it exits.

Known-good test for the responding motor `0x01` on `can1`:

```bash
./test_enable_motor_0x01.sh
```

Disable the same motor:

```bash
./disable_motor_0x01.sh
```

Disable all cove-controls IDs `0x01` through `0x07`:

```bash
./disable_dm_motors.py --channel can1 --all-cove-ids
```

The default motor map matches the seven motor IDs in `cove-controls`:

- `0x01`/`0x11` DM10010
- `0x02`/`0x12` DM4340
- `0x03`/`0x13` DM10010
- `0x04`/`0x14` DM4340
- `0x05`/`0x15` DM10010
- `0x06`/`0x16` DM4340
- `0x07`/`0x17` DM10010
