# CANnectivity HPM5321

Workspace for the HPM5321 USB High Speed to dual isolated CAN-FD adapter.

This project combines:
- **CANnectivity** (upstream core)
- **Zephyr 3.7.x** (with HPM SDK glue layers)
- **HPM5321 Support** (MCAN driver, CherryUSB GS_USB class)

## Build

```bash
source ~/zephyrproject/.venv/bin/activate
source scripts/env.sh
west build -p always -b hpm5321_canfd_bridge app
```

## Debug

Debug overlays (see `app/prj_debug*.conf`):

```bash
west build -p always -b hpm5321_canfd_bridge app -DOVERLAY_CONFIG=prj_debug.conf

west build -p always -b hpm5321_canfd_bridge app -DOVERLAY_CONFIG=prj_debug_extra.conf

# combine both
west build -p always -b hpm5321_canfd_bridge app -DOVERLAY_CONFIG="prj_debug.conf;prj_debug_extra.conf"
```

## Performance

**Configuration:** USB High Speed (480 Mbps) | CAN FD @ 8M/1M

| Scenario | Payload | Frame | Throughput |
| :--- | :--- | :--- | :--- |
| **TX → External (1ch)** | 0 B | Std | **~30,000 PPS** |
| | 64 B | Std | **~10,000 PPS** |
| | 0 B | Ext | **~18,100 PPS** |
| | 64 B | Ext | **~8,180 PPS** |
| **Loopback** | 0 B | Std | **~22,300 PPS** |
| | 64 B | Std | **~10,000 PPS** |
| | 0 B | Ext | **~18,100 PPS** |
| | 64 B | Ext | **~8,180 PPS** |

## License

Apache-2.0
