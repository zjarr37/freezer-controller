# Freezer controller

ESP32 replacement controller for a Whirlpool WZF34X16DW upright freezer, whose stock board kept rebooting and skipping defrost.

- Holds temperature, runs pulsed defrosts (same pattern as the Whirlpool tech sheet), protects the compressor with minimum off times.
- Survives failures: a dead cabinet sensor falls back to the backup sensor, then to a pattern learned from your freezer's own last week of running. The defrost countdown and baseline survive reboots.
- Catches problems: stuck relays, dead heater, dead or stalling compressor, not cooling, too warm, sensor faults, brownouts and crashes.
- Display on the door, a web app on your WiFi, ntfy phone alerts and commands, and a healthchecks.io heartbeat so you hear about it if the board loses power.
- Optional door sensor (49E hall): ajar alarm, opens per day, door marks on the graphs. After a long opening, it runs the compressor sooner if it's on the learned pattern.
- Baseline test: runs the freezer on the learned pattern alone (as if the cabinet sensor had died) while still watching the real temperature. You can run it for 1 hour to 30 days, or with no limit. It ends early if the freezer gets too warm or cold or a fault comes up, then gives you a summary.
- History up to a year: 1-minute detail for 2 days, 10-minute for 8 days, hourly for 3 months, daily for 2 years. The coarse tiers keep min/max bands, so short spikes still show up. There's also a 1-second view of the last hour (not kept across reboots).
- Crash black box: the last 10 minutes at 1 s, plus the last 30 s at 10 Hz (current, 5 V rail, relay pins), and a snapshot of the tasks. It survives crashes, watchdog resets and brownouts, but not a full power cut. Three crashes in a row put it into safe mode (control only, no network) for 6 hours.
- Each sensor has an "installed" checkbox, so you can run without the door, 5 V, backup or current sensors.

**Playable demo:** the same web app with a simulated freezer running in the browser (`dist/demo.html`).

## What's in here

| Path | What |
|------|------|
| `firmware/FreezerController/` | Arduino sketch. Open `FreezerController.ino` |
| `firmware/.../config.h` | The few settings needed before flashing (stage, pins, time zone) |
| `firmware/.../src/core/` | The control logic. Plain C++, no hardware code, shared with the simulator |
| `web/` | Web app source (`index.html`), JS port of the core (`engine.js`), demo backend (`demo.js`) |
| `sim/` | Host simulator, scenario tests, plots, and the C++ ↔ JS cross-check |
| `tools/build_web.py` | Rebuilds `dist/demo.html` and the firmware's embedded page after editing `web/` |
| `docs/WIRING.md` | Pinout, ribbon map, relay box wiring |

## Flashing

1. Install the **Arduino IDE** and the **esp32 by Espressif** boards package (version 3.x).
2. Library Manager: install **Adafruit ST7735 and ST7789 Library** (pulls in Adafruit GFX), **OneWire**, and **DallasTemperature**. Skip the last two if you set `USE_DS18B20 0` in `config.h`.
3. Board: **ESP32 Dev Module**. Partition scheme: **Default 4MB with spiffs** (history is saved there).
4. Open `firmware/FreezerController/FreezerController.ino`, check `config.h`, upload.

The firmware has been type-checked but never compiled against the real ESP32 core, so expect a fix or two on the first build. Paste me the error text.

## Bring-up, one stage at a time

**Bench first (no freezer):** set `START_IN_SIM_MODE true`, flash, and connect only the ESP32 and display. A model freezer feeds the readings and the relays stay off. Check the display, then the web app and its Sim tab. Next, wire up the relays with nothing on their contacts and use *Settings → Relay test* to hear them click.

Then set sim mode off, wire it into the freezer, and raise `STAGE` as each step proves itself:

| Stage | Turns on | Prove it by |
|-------|----------|-------------|
| 1 | Control + display, WiFi off | A few days holding temperature, at least one defrost that ends on temperature |
| 2 | WiFi + web app | Graphs and log look right; calibrate the sensors |
| 3 | ntfy alerts/commands + heartbeat | Send a test alert, try `status` from the phone, unplug it once to see the heartbeat alert |

The baseline (used if sensors die) learns passively from the start and is ready after about 20 compressor cycles.

## First-time WiFi

With no saved network, the board starts a WiFi network called **Freezer-Setup** (password `freezer123`). Join it from your phone, and the setup page opens (or go to `192.168.4.1/setup`). Enter your home WiFi. After that the app is at **http://freezer.local** (or the IP shown in the app's Health card and on your router). The freezer keeps running during all of this.

## Phone alerts (ntfy)

1. Install the **ntfy** app.
2. In the web app: *Settings → Phone alerts → Topic → New* generates a random 20-letter topic. Save it, and write it down.
3. In the ntfy app, subscribe to that topic (server ntfy.sh).
4. Tap *Send test alert*.

You'll get alerts when problems start and when they clear. Critical ones (too warm, not cooling, stuck relays, stalls) come in at top priority. Send these from the ntfy app:

| Command | Does |
|---------|------|
| `status` | Replies with temps, state, next defrost, any problems |
| `defrost` | Starts a defrost now |
| `end defrost` | Cuts a defrost short |
| `set 0` | Sets the target temperature (−20 to 20°F) |
| `help` | Lists the commands |

The firmware's limits can't be overridden from the phone or the web app: minimum compressor rest, heater time limit, setting ranges.

## Heartbeat (power-loss alerts)

1. Make a free account at **healthchecks.io**, add a check with period **5 minutes** and grace **10 minutes**.
2. Under Integrations, add **ntfy** (same topic) or email.
3. Paste the check's ping URL into *Settings → Phone alerts → Heartbeat URL*.

If the board stops checking in (power out, crash, WiFi down), healthchecks alerts you. When power returns, the board itself also reports roughly how long it was off.

## Phone commands

Send these to your command topic: `status`, `defrost`, `end defrost`, `set <°F>`, `test` (baseline test summary), `end test`, `help`.

## Memory use

History takes about 100 KB of RAM and is saved to flash hourly (so a power cut loses at most the last hour of fine detail). The black box uses about 5 KB of RTC-retained RAM, which isn't worn by rewriting.

## Calibration

*Settings → Sensors*: put a sensor in a cup of ice water for 3 minutes, then tap "in ice water" (sets 32°F). For a second point, put your thermometer right next to the sensor in the freezer, type its reading, and tap Set. Two points correct both offset and slope.

## Simulator

```sh
cd sim
./build.sh && ./host_sim        # all scenarios, pass/fail
python3 plot.py                 # graphs into sim/out/png
./host_sim trace && node crosscheck.js   # confirms web/engine.js matches the C++ core
```

Scenarios: normal running, 95°F garage, cabinet sensor failure (with and without backup), drifting sensor, evap sensor failure, evap sensor not fitted, door left open, door sensor fault, long door opening on the fallback pattern, 5 V sag, baseline test (a week, a bail-out, a time limit), burned-out heater, dead compressor, stalling compressor, welded relays, dead current sensor, power cut mid-defrost, and a no-defrost run that recreates the old board's failure.

## Changing the web app

Edit files in `web/`, then run `python3 tools/build_web.py`. That regenerates `dist/demo.html` and `firmware/FreezerController/web_ui.h`. Reflash to update the board.
