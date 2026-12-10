# mavlink-gcs

[![CI](https://github.com/CameronCoffee/mavlink-gcs/actions/workflows/ci.yml/badge.svg)](https://github.com/CameronCoffee/mavlink-gcs/actions/workflows/ci.yml)

A C++20 ground control station that talks [MAVLink](https://mavlink.io) to a drone or underwater
vehicle autopilot:
live telemetry, link monitoring, commands with acknowledgement, and mission upload with read-back
verification. Developed and tested against the real ArduCopter autopilot running in simulation
(ArduPilot SITL), with an end-to-end flight test in CI. It also runs the underwater autopilot,
ArduSub, with an end-to-end dive test ([step 6](#step-6-underwater-vehicle-ardusub)).

```
[  10.0 s] 3D fix; uploading 7-item square mission
[  10.0 s] upload: success: 7 items accepted
[  10.0 s] read-back verified: 7 items match
[  43.5 s] vehicle: Arming motors
[  44.0 s] mission started
[  55.8 s] reached mission item 1
   ...
[ 130.8 s] reached mission item 6
 RESULT        : PASS
```

## Highlights

- **Protocol logic, not an SDK:** framing, CRC and packing come from the official MAVLink C headers
  ([c_library_v2](https://github.com/mavlink/c_library_v2)); the
  [command protocol](https://mavlink.io/en/services/command.html) (ACK matching, resend with
  `confirmation`, IN_PROGRESS) and the [mission protocol](https://mavlink.io/en/services/mission.html)
  (vehicle-driven upload, download, retries, NACKs) are implemented here, rather than taken from a
  higher-level library such as MAVSDK
- **Fail-safe behaviour:** link-loss detection, command sequences that stop at the first failure
  (no arming after a failed mode change), and timeouts reported as "not confirmed" rather than
  "not done", because a delayed command can still be executed
- **Testable design:** protocol logic has no I/O and takes time as a parameter, so 136 GoogleTest /
  gMock tests check timing to the millisecond without sleeping
- **CI:** every push builds, runs the unit tests, then starts ArduPilot SITL in Docker and flies a
  full mission headless, then does the same underwater with ArduSub, failing the build if any step
  doesn't happen

## Quick start

Needs Docker only.

```
docker compose up -d --build sitl                       # simulated quadcopter (first build ~4 min)
docker compose run --rm dev bash -c "cmake -S /src -B /build -G Ninja && cmake --build /build && ctest --test-dir /build"
docker compose run --rm dev /build/gcs sitl 5760        # interactive ground station
> takeoff 10
> mission square 40 15
> mission fly
docker compose run --rm dev /build/flight_test sitl 5760   # the CI flight test
```

## Architecture

```
 main.cpp (socket, keyboard, terminal)     e2e/flight_test_main.cpp (CI: socket, terminal)
        │                                         │
        GroundStation  reports events, status     FlightTest  upload, arm, run, judge
        │   └── Console  typed commands           │
        │         ├── PlanExecutor   send a plan, or log why it was refused
        │         ├── MissionService upload and verify, download ◄── FlightTest too
        │         └── plan::  steps still needed for takeoff / arm / mission  (no I/O, no state)
        │
        │   Vehicle (interface) ── Copter | Submarine    all that differs by kind of vehicle
        └──────────────────┬──────────────────────┘
                     VehicleSession   one pass of the event loop: connect, heartbeat, dispatch
                           ├── Telemetry       vehicle state, link health    (no I/O, time passed in)
                           ├── CommandClient   COMMAND_LONG / COMMAND_ACK    (no I/O, time passed in)
                           ├── MissionClient   mission upload / download     (no I/O, time passed in)
                           └── MavlinkLink     framing, CRC, packing   (official MAVLink C headers)
                                    └── Connection (interface) ── TcpTransport (POSIX) | FakeVehicle (tests)
```

**No I/O, time passed in:** the class never touches the network or reads the clock itself. It sends
messages through a function it is given, and each call is told the current time. The program wires
these to TCP and the system clock; the unit tests wire them to a list of captured messages and a fake
clock, so timeouts and resends are checked to the millisecond without waiting.
**No state:** `plan::` is plain functions whose result depends only on their arguments.
**Hidden implementations:** a header holds only an abstract interface and a `make_...` function. The
concrete class and its data are in the `.cpp` file, so other code cannot depend on them.
**One place knows the vehicle type:** `Console` and `FlightTest` get a `Vehicle` from a
`VehicleRegistry`, created in `main()`, and never test the type themselves.

| Path | Contents |
|------|----------|
| `include/gcs/`, `src/` | the library: transport, link, telemetry, commands, missions, session, ground station, flight test |
| `src/main.cpp` | interactive console: socket, keyboard thread and output (logic is in `src/ground_station.cpp` and `src/console.cpp`) |
| `e2e/flight_test_main.cpp` | headless end-to-end test against a live vehicle |
| `tests/` | GoogleTest / gMock unit tests |
| `sim/` | ArduPilot SITL Dockerfiles (`copter.Dockerfile`, `sub.Dockerfile`) and a pymavlink smoke test |
| `.github/workflows/ci.yml` | build, unit tests, SITL flight |

The sections below record how it was built, step by step, with what was verified at each stage.

---

## Step 1: simulated drone (ArduPilot SITL in Docker)

The real ArduCopter autopilot runs headless in Docker against ArduPilot's built-in physics model.
No hardware, Gazebo or GUI needed. Home position: Albert Park, Melbourne.

```
docker compose up -d --build     # first build takes about 4 minutes
docker logs -f sitl              # "SERIAL0 on TCP port 5760" = ready
docker compose down              # stop
```

MAVLink links (TCP, from Windows or another container):

| Port | Link    | Use                                   |
|------|---------|---------------------------------------|
| 5760 | SERIAL0 | primary link (QGroundControl / GCS)   |
| 5762 | SERIAL1 | second link (scripts / tests)         |
| 5763 | SERIAL2 | spare                                 |

On a fresh start the simulator waits for a client on 5760 before running.
The EKF takes about 30-40 seconds after that before the vehicle can arm.

### Smoke test

Connects, reads telemetry, arms, takes off to 10 m and lands (pymavlink):

```
docker run --rm -v "%cd%/sim:/work" mavlink-gcs/ardupilot-sitl:copter-4.5 ^
    python3 /work/smoke_test.py tcp:host.docker.internal:5760
```

Prints `PASS` at the end.

### Watch it in QGroundControl (optional)

1. Install QGroundControl for Windows.
2. Application Settings > Comm Links > Add: type **TCP**, host **127.0.0.1**, port **5760**.
3. Connect. The drone appears at Albert Park and can be flown from the map.

QGroundControl and the smoke test can't share port 5760 at the same time; point one of them at 5762.

## Step 2: C++ ground station (telemetry and link monitoring)

C++20, built and run in a Linux container (`docker/dev.Dockerfile`). Dependencies are fetched by CMake:
[mavlink/c_library_v2](https://github.com/mavlink/c_library_v2) (header-only MAVLink, ardupilotmega dialect)
and [GoogleTest / gMock](https://github.com/google/googletest) v1.15.2.

```
docker compose run --rm dev bash -c "cmake -S /src -B /build -G Ninja && cmake --build /build && ctest --test-dir /build"
docker compose run --rm dev /build/gcs sitl 5760      # Ctrl-C to stop
```

What it does:

- connects over TCP and sends a GCS `HEARTBEAT` at 1 Hz
- locks onto the first autopilot heartbeat (ignores other systems and GCS heartbeats)
- requests telemetry with `MAV_CMD_SET_MESSAGE_INTERVAL`: position, attitude and VFR_HUD at 4 Hz, battery and GPS at 1 Hz
- prints mode, armed state, position, altitude, heading, speed, climb, attitude, battery and GPS once a second,
  plus the vehicle's `STATUSTEXT` messages
- reports `LINK LOST` after 3 s without a vehicle heartbeat, and re-requests telemetry when it returns
- reconnects if the TCP connection drops

### Design

```
 main.cpp ── Telemetry (vehicle state + link health; no I/O, time passed in)
    │
    └─ MavlinkLink (framing, CRC, packing) ── Transport (interface)
                                                 ├─ TcpTransport (POSIX sockets)
                                                 └─ MockTransport (gMock, unit tests)
```

| File | Role |
|------|------|
| `include/gcs/transport.hpp` | byte-stream interface, so the protocol code is testable and TCP can be swapped for UDP/serial |
| `src/tcp_transport.cpp` | TCP client: `poll` with timeout, `TCP_NODELAY`, `MSG_NOSIGNAL` |
| `src/mavlink_link.cpp` | byte-by-byte parsing into CRC-checked messages, parse-error count, heartbeat and message-interval requests |
| `src/telemetry.cpp` | applies messages to `VehicleState` (unit conversion, unknown-value handling), link timeout, ArduCopter mode names |
| `src/console.cpp` | the typed commands: parsing, validation, the link check, mission upload → read-back → verify, status line |
| `src/plans.cpp` | command sequences from the vehicle state: only the steps still needed (GUIDED, arm, ...) |
| `src/vehicle_session.cpp` | the event loop shared by both programs: connect/reconnect, heartbeat, dispatch, telemetry requests |
| `src/ground_station.cpp` | what the console app reports: link changes, vehicle messages, mission progress, status line |
| `src/main.cpp` | console app: socket, keyboard thread, output |

### Tests

See [Testing](#testing) for the framework and layout. At this step:

- heartbeat → identity, flight mode, armed state; GCS heartbeats don't count as a vehicle
- link timeout boundary and recovery (time is passed in, no sleeping)
- unit conversion: 1e7 degrees, millimetres, radians
- messages before lock-on and from other systems are ignored
- 50-character `STATUSTEXT` with no null terminator
- a message split across three reads is reassembled once; a corrupted message is dropped and counted
- outgoing heartbeat and `SET_MESSAGE_INTERVAL` decoded and checked field by field

### Verified against SITL

- full flight followed live (armed, climb to 10 m, LAND, touchdown, disarm) while the smoke test flew the drone over port 5762
- `docker pause sitl` for 6 s: `LINK LOST` after 3 s, `LINK OK` and telemetry re-requested on resume, 0 parse errors

## Step 3: commands with acknowledgement, resend and timeout

```
docker compose run --rm dev /build/gcs sitl 5760
> takeoff 10        # GUIDED + arm if needed, then take off
> mode loiter
> rtl
> help
```

Commands: `status`, `watch on|off`, `arm`, `disarm`, `mode <name>`, `takeoff [m]`, `land`, `rtl`, `quit`.
Input is read on its own thread, so typing never blocks the MAVLink loop.

`CommandClient` (`src/command.cpp`) implements the MAVLink command protocol for `COMMAND_LONG`:

- one command in flight at a time; later ones queue in order
- `COMMAND_ACK` is matched on command id and vehicle system id
- no ACK within 1.5 s: resend with `confirmation` incremented, up to 3 attempts, then `timed out`
- `MAV_RESULT_IN_PROGRESS`: stop resending and wait up to 10 s for the final result
- accepted / denied / failed / unsupported / temporarily rejected reported to a callback
- `submit_sequence()` for steps that depend on each other (`takeoff` = mode GUIDED → arm → takeoff):
  if a step isn't accepted, the rest of **that sequence** is cancelled and never transmitted (no
  arming after a failed mode change). Commands submitted separately are unaffected. The rule lives
  in `CommandClient`, so it's unit-tested and the console and the flight test share it.
- `cancel_all()` for an explicit "stop everything"

Like `Telemetry`, it does no I/O (sending goes through a function) and takes time as a parameter,
so its unit tests cover the timing exactly: resend at 1500 ms not 1499, late ACK after a resend,
IN_PROGRESS, ACKs for other commands or systems, ordering, a failed or timed-out step cancelling
only its own sequence, and `cancel_all()`.

### Verified against SITL

- `takeoff 10` from the ground: mode GUIDED, arm, takeoff all accepted within a second; climbed to 10.0 m
- `disarm` in flight: **failed** (ArduPilot refuses to disarm while flying), vehicle kept flying
- `mode loiter`, `rtl`: accepted; returned, landed and disarmed itself
- SITL frozen just before `mode alt_hold`: 3 transmissions 1.5 s apart, then timed out.
  On resume the vehicle processed the buffered command and **did** switch to ALT_HOLD.
  A timeout means "not confirmed", not "not executed": the heartbeat is the source of truth,
  and the timeout message says so.

## Step 4: missions (upload, verify by read-back, fly)

```
> mission square 40 15     # upload a 40 m square at 15 m around the vehicle, then verify it
> mission show             # download and list the vehicle's mission
> mission fly              # GUIDED + arm if needed, then AUTO + MAV_CMD_MISSION_START
```

`MissionClient` (`src/mission.cpp`) implements the client side of the
[MAVLink mission protocol](https://mavlink.io/en/services/mission.html) for `MAV_MISSION_TYPE_MISSION`:

```
upload:    GCS MISSION_COUNT ──► vehicle MISSION_REQUEST_INT(seq) ──► GCS MISSION_ITEM_INT(seq)
           ... once per seq the vehicle asks for ...                ──► vehicle MISSION_ACK
download:  GCS MISSION_REQUEST_LIST ──► vehicle MISSION_COUNT ──► GCS MISSION_REQUEST_INT(seq)
           ──► vehicle MISSION_ITEM_INT(seq) ... ──► GCS MISSION_ACK
```

- the vehicle drives an upload: repeated and out-of-order requests are answered as asked
- the other side quiet for 1.5 s: resend the last message (count, item or request), up to 4 times;
  any progress resets the retry count
- a request beyond the mission is NACKed with `MAV_MISSION_INVALID_SEQUENCE`; a vehicle error ACK
  is reported with its `MAV_MISSION_RESULT` code; cancelling an upload NACKs it so the vehicle stops waiting
- duplicate items during download are ignored; a missing one is re-requested
- one transfer at a time; messages from other systems or for fence/rally missions are ignored

**ArduPilot quirk:** item 0 is the home position and is overwritten by the vehicle, so the square
mission puts a placeholder there and starts at item 1 (takeoff, four corners, return to launch).

**Verify by read-back:** after every upload the mission is downloaded again and compared item by item
(command, frame, position, altitude). Item 0 is skipped, INT and float frames count as equal, and
return-to-launch is compared on its command only, since it has no position.

Progress comes from `MISSION_CURRENT` (requested at 1 Hz) and `MISSION_ITEM_REACHED`.

The `MissionClientTest` fixture plays the vehicle side of the protocol: the happy paths, repeated/out-of-order
requests, resend and timeout timing, error ACKs, out-of-range requests, cancel, empty missions,
duplicate and missing items, the square geometry (corners 40 m apart) and the comparison rules.

### Verified against SITL

- upload 7 items accepted ("Flight plan received"); read back and verified
- `mission fly`: GUIDED, arm, AUTO, mission start all accepted; took off to 15 m, flew the four
  corners at about 6 m/s (each logged as reached), returned, landed and disarmed: about 85 s
- the first verification run flagged item 6: ArduPilot stores return-to-launch with its own frame
  and coordinates. Comparison now ignores fields a command doesn't use, and mismatch messages show
  the raw frame.

## Testing

[GoogleTest](https://github.com/google/googletest) with gMock, fetched by CMake. `gtest_discover_tests`
registers each test with CTest individually.

```
docker compose run --rm dev bash -c "cmake --build /build && ctest --test-dir /build --output-on-failure"
```

136 tests, all passing:

| Suite | Tests | Style |
|-------|-------|-------|
| `Telemetry` | 10 | plain `TEST`: decoding, unit conversion, link timeout boundary, lock-on, mission progress, mode names |
| `MavlinkLink` | 8 | `MockTransport` (gMock): reads scripted with actions, writes captured; `Times(0)` / `WillOnce` check exactly what goes on the wire; each link owns its parser state, and `reset_parser()` drops a half message |
| `CommandClientTest` | 15 | `TEST_F` fixture with a fake clock: resend at 1500 ms not 1499, IN_PROGRESS, ordering, sequences (a failed or timed-out step cancels only the rest of its own sequence), `cancel_all()` |
| `CommandResultMapping` | 4 | `TEST_P`, one case per `MAV_RESULT` |
| `CommandClientSender` | 1 | `MockFunction` as the send function: a failed send is retried |
| `CommandBuilders` | 2 | command parameters and mode names |
| `MissionClientTest` | 12 | `TEST_F` fixture that plays the vehicle side of the mission protocol |
| `MissionSquare`, `MissionDiveSquare`, `MissionCompare` | 4 | mission geometry and read-back comparison rules |
| `Plans` | 9 | plain `TEST` on stateless functions: which steps each vehicle state needs |
| `ConsoleTest` | 33 | `TEST_F` wiring `Console` to the real `Telemetry` and clients with captured sends, a fake clock and captured output; the test plays the vehicle (link loss, a denied mode change cancelling a takeoff, a full upload → read-back → verify, a mismatch, and the submarine commands) |
| `PlanExecutorTest` | 3 | refusals, no link, and the result of each step |
| `MissionServiceTest` | 3 | upload then read-back, a rejected upload, one transfer at a time |
| `VehicleSessionTest` | 5 | `FakeVehicle` behind the connection interface: heartbeat timing, telemetry requests, reconnection |
| `GroundStationTest` | 6 | link up/down, the silent-vehicle warning, new messages logged once, the status line |
| `FlightTestTest` | 9 | the pass and fail rules for copter and submarine, without a simulator |
| `Vehicle` | 12 | what differs between `Copter` and `Submarine`: height, mode lookup, refused commands, square missions, when to disarm |

Conventions:

- `ASSERT_*` for preconditions (stops the test, e.g. before indexing a vector), `EXPECT_*` for everything else
- `PrintTo` overloads (`tests/test_support.hpp`) so failures show `accepted` / `timed out`, not enum bytes
- MAVLink structs are packed, so misaligned fields can't bind to `EXPECT_EQ`'s const references:
  tests copy them first (`EXPECT_EQ(+msg.seq, 3)`)
- no sleeping anywhere: time is a parameter of the code under test

## Step 5: end-to-end flight test and CI

`e2e/flight_test_main.cpp` is a headless test against a live vehicle (the logic is `FlightTest`, `src/flight_test.cpp`). It:

1. waits for the vehicle and a 3D GPS fix
2. uploads a 40 m square mission at 15 m, reads it back and verifies it
3. arms, retrying every 3 s while pre-arm checks fail (a fresh SITL needs ~40 s for its EKF)
4. switches to AUTO and starts the mission
5. passes when every mission item has been reached, mission altitude was reached, and the
   vehicle has landed and disarmed; fails on any rejected step, link loss or a 300 s timeout

The final `MISSION_ITEM_REACHED` can arrive just after the disarm, so the check allows 3 s of grace.

`.github/workflows/ci.yml` runs three jobs on Ubuntu 24.04:

- **Build and unit tests:** CMake + Ninja, `ctest`
- **End-to-end flight in ArduPilot SITL:** builds the SITL image (cached between runs), starts it,
  builds and runs `flight_test`, and prints the SITL log on failure
- **End-to-end dive in ArduSub SITL:** the same with the underwater simulator

Verified locally against a freshly created SITL container: PASS in 131 s (12 arm attempts while
the EKF converged, 6 of 6 items reached, max altitude 15.1 m, 0 parse errors). Also built on
Ubuntu 24.04 / GCC 13 (the CI runner's toolchain): no warnings, 45/45 tests pass.

## Step 6: underwater vehicle (ArduSub)

The same ground station drives ArduPilot's submarine firmware, ArduSub, against its simulated
six-thruster vehicle (`sim/sub.Dockerfile`, Port Phillip, Melbourne). It uses the same ports as the
copter, so run one simulator at a time.

```
docker compose down
docker compose up -d --build sitl-sub                   # first build takes several minutes
docker compose run --rm dev /build/gcs sitl-sub 5760
> mission square 20 5      # 20 m square, 5 m deep, then surface; verified by read-back
> mission fly
> surface                  # at any time
docker compose run --rm dev /build/flight_test sitl-sub 5760   # the CI dive test
```

What changes for a submarine, chosen from the `HEARTBEAT` vehicle type:

- **One interface:** what differs is in `Vehicle` (`include/gcs/vehicle.hpp`), implemented by
  `Copter` and `Submarine`; another kind of vehicle is a new class and an entry in `VehicleRegistry`.
- **Mode names:** ArduSub has its own list, and the same number can mean something else
  (9 is `LAND` on a copter, `SURFACE` on a sub)
- **Fail-safe:** `takeoff`, `land` and `rtl` are refused by the ground station rather than sent
- **Depth:** the status line shows depth (negative relative altitude)
- **Mission:** four waypoints at depth, then a `NAV_LAND` item, which ArduSub treats as "surface";
  there is no takeoff or return-to-launch
- **Disarm:** ArduSub stays armed after surfacing, so the dive test disarms it

Verified against SITL: 5 of 5 mission items reached, maximum depth 5.2 m, surfaced and disarmed,
0 parse errors, in 156 s. The simulator provides GPS underwater, which a real vehicle would not
have, so real underwater navigation is out of scope here.

## License

[MIT](LICENSE). The MAVLink headers and GoogleTest fetched at build time keep their own licences.
