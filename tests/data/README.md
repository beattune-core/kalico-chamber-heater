# Log replay data

Trimmed `Stats` extracts from the honserus printer (`pi@honserus.home.beattune.de`, Kalico `klippy.log`).
Each line is reduced to `Stats <t>: heater_chamber: target=… temp=… pwm=… chamber: target=… temp=… pwm=…`.
Files contain only those lines (no other log output).

| File | Source log | Session | `t` window | Lines | What it shows |
|---|---|---|---|---|---|
| `dec04_heatup_door.log` | `klippy.log.2026-12-04` (lines 1–83927) | Start printer at Fri Dec 4 02:31:32 2026 | 21118.5 – 21548.8 | 431 | Heat-up and door event; ends at the last Stats before the shutdown |
| `dec04_hold.log` | `klippy.log.2026-12-04` | Start printer at Fri Dec 4 02:31:32 2026 | 19200.8 – 21099.4 | 1897 | Steady hold at target |
| `dec03_fin_drop.log` | `klippy.log.2026-12-03` | Start printer at Thu Dec 3 23:55:55 2026 | 6930.1 – 7096.4 | 167 | Dec 3 fin drop (cause unconfirmed); requested window 6930–7160 was cut short at end of file |

## Shutdown time (Dec 4)

The Klipper shutdown message `Heater heater_chamber not heating at expected rate` is at line 83928 of
`klippy.log.2026-12-04`. The last Stats line before it is `t=21548.8` (line 83927, the last line of
`dec04_heatup_door.log`); the next Stats line after it is `t=21549.8` (line 84700). The shutdown therefore
falls between `t=21548.8` and `t=21549.8`.
