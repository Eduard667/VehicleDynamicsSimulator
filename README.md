# Vehicle Dynamics Simulator - 14 Degrees of Freedom
 Eduard Stefan

A car with a rigid chassis (six degrees of freedom), four suspension corners, a wheel on each corner that spins and moves vertically, and a tyre model with slip ratio and slip angle. You drive it with the keyboard on a varied full course, a closed-loop circuit, or flat and bumpy straights. The full course features corners, bumps, potholes, a rippled section and a hill. Six cameras let you see it from the chase position, either side, above, from the cabin, or on a free orbit.

## Current Vehicle Model

The simulator models a rear-wheel-drive 1993 Mazda MX-5 NA 1.6. The published dimensions and performance references are combined with clearly identified estimated values for suspension, tyre, inertia, and aerodynamic parameters.

### Vehicle Parameters

- Simulation mass: 1,035 kg, representing approximately 960 kg kerb mass plus a 75 kg driver.
- Engine: approximately 130 N·m peak torque with an interpolated torque curve.
- Transmission: five-speed manual gearbox with engine-speed-based shifting and shift interruption.
- Final drive: 4.300:1.
- Wheelbase: 2,265 mm.
- Mean track width: approximately 1,419 mm.
- Tyres: 185/60 R14 with a 0.285 m effective loaded radius.
- Maximum steering angle: 0.52 rad.

### Degrees of Freedom

The model has 14 physical degrees of freedom:

- Six chassis degrees of freedom: three translations and three rotations for roll, pitch, and yaw.
- Four independent wheel vertical degrees of freedom.
- Four independent wheel-spin degrees of freedom.

The numerical state contains additional position, velocity, orientation, and angular-rate values needed to integrate these degrees of freedom.

### Physics Features

- Fixed-step fourth-order Runge-Kutta integration at a 1 ms timestep.
- Spring and damper suspension at each corner.
- Combined longitudinal and lateral tyre slip with friction-circle limiting.
- Wheel load transfer, wheel lift-off, braking, acceleration, and aerodynamic drag.
- Engine torque, five-speed gearbox, rear-wheel drive, braking, rolling resistance, and wheel spin.
- Road centreline projection with bumps, potholes, ripples, hills, and corners.
- Real-time telemetry, six camera modes, course map, and live vehicle setup controls.

Some values are estimates rather than measured vehicle data. The tyre model does not include relaxation length, aligning torque, camber effects, or a measured Magic Formula. Suspension link geometry, roll centres, anti-dive, and grass or kerb friction are also outside the current model.

## Build and run

Requirements: CMake 3.16 or newer, a C++20 compiler, and Ninja. GUI builds also require OpenGL 3.3 and internet access on the first configure; CMake downloads GLFW 3.4 and Dear ImGui v1.91.9. All commands below assume the repository root is the current directory.

Each platform has the same three configurations: GUI with tests, GUI without tests, and tests-only (headless). The benchmark executable is also built in each configuration.

### Windows

Install CMake and Ninja, then run the commands from a Visual Studio 2022 Developer PowerShell or Developer Command Prompt.

#### GUI build with tests

```powershell
cmake -S . -B build-gui-tests -G Ninja `
    -DCMAKE_BUILD_TYPE=Release `
    -DVDS_BUILD_GUI=ON `
    -DVDS_BUILD_TESTS=ON
cmake --build build-gui-tests
ctest --test-dir build-gui-tests --output-on-failure
.\build-gui-tests\vds_chassis.exe
```

#### GUI build without tests

```powershell
cmake -S . -B build-gui -G Ninja `
    -DCMAKE_BUILD_TYPE=Release `
    -DVDS_BUILD_GUI=ON `
    -DVDS_BUILD_TESTS=OFF
cmake --build build-gui
.\build-gui\vds_chassis.exe
```

#### Tests-only (headless) build

```powershell
cmake -S . -B build-headless -G Ninja `
    -DCMAKE_BUILD_TYPE=Release `
    -DVDS_BUILD_GUI=OFF `
    -DVDS_BUILD_TESTS=ON
cmake --build build-headless
ctest --test-dir build-headless --output-on-failure
.\build-headless\mx5_benchmark.exe
```

### Linux

Install CMake, Ninja, a C++20 compiler, and the OpenGL and GLFW platform development packages for your distribution. For Debian or Ubuntu, the following installs build tools and dependencies for GLFW's X11 and Wayland backends:

```sh
sudo apt install build-essential cmake ninja-build pkg-config \
    libgl1-mesa-dev libx11-dev libxrandr-dev libxinerama-dev \
    libxcursor-dev libxi-dev libxext-dev libxfixes-dev \
    libwayland-dev libwayland-bin libxkbcommon-dev wayland-protocols
```

#### GUI build with tests

```sh
cmake -S . -B build-gui-tests -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=ON \
    -DVDS_BUILD_TESTS=ON
cmake --build build-gui-tests
ctest --test-dir build-gui-tests --output-on-failure
./build-gui-tests/vds_chassis
```

#### GUI build without tests

```sh
cmake -S . -B build-gui -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=ON \
    -DVDS_BUILD_TESTS=OFF
cmake --build build-gui
./build-gui/vds_chassis
```

#### Tests-only (headless) build

```sh
cmake -S . -B build-headless -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=OFF \
    -DVDS_BUILD_TESTS=ON
cmake --build build-headless
ctest --test-dir build-headless --output-on-failure
./build-headless/mx5_benchmark
```

### macOS

Install the Xcode Command Line Tools (`xcode-select --install`), CMake, and Ninja. macOS provides the required OpenGL framework.

#### GUI build with tests

```sh
cmake -S . -B build-gui-tests -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=ON \
    -DVDS_BUILD_TESTS=ON
cmake --build build-gui-tests
ctest --test-dir build-gui-tests --output-on-failure
./build-gui-tests/vds_chassis
```

#### GUI build without tests

```sh
cmake -S . -B build-gui -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=ON \
    -DVDS_BUILD_TESTS=OFF
cmake --build build-gui
./build-gui/vds_chassis
```

#### Tests-only (headless) build

```sh
cmake -S . -B build-headless -G Ninja \
    -DCMAKE_BUILD_TYPE=Release \
    -DVDS_BUILD_GUI=OFF \
    -DVDS_BUILD_TESTS=ON
cmake --build build-headless
ctest --test-dir build-headless --output-on-failure
./build-headless/mx5_benchmark
```

If a build directory was previously configured with different options or a different generator, use a new build directory or remove the old one before reconfiguring it.


#### Clean the project (on unix)

```sh
rm -rf -- build build-gui build-gui-tests build-headless
```
#### Then verify 
```sh
git status --short
git diff --check
```
## Controls

| Key | Action |
|---|---|
| W or Up | Throttle (rises over about 0.4 s, falls quickly when released) |
| S or Down | Brake |
| A or Left | Steer left (+1 is full left) |
| D or Right | Steer right |
| R | Reset the car to the start of the course |
| Esc | Open or close the setup menu (the car stops while it is open) |
| 1 | Chase camera (behind and above, looking ahead) |
| 2 | Side camera, left |
| 3 | Side camera, right |
| 4 | Top-down camera (heading points up the screen) |
| 5 | Cabin camera (the driver's view, with dashboard and steering wheel) |
| 6 | Orbit camera: drag with the left mouse button to turn it, use the wheel to zoom |
| C | Next camera |
| M | Show or hide the full track map |

## The course

The default course is about 610 m long. Starting from the line, it has a speed bump, a pothole on the left, a rippled straight, a long hill, a 90° right, a 100° left, a chicane (45° left then 45° right), three speed bumps on the long straight, and a 180° left hairpin with a pothole and a kerb-like bump. The setup menu also offers a roughly 607 m closed loop with sweeping and tight turns, four speed bumps, rumble-strip ripples and potholes, plus a 300 m bumpy straight and an 800 m flat straight. The minimap follows the track around the car; M shows the whole course.

## The setup menu

Esc opens sliders for the body mass, front and rear spring stiffness, front and rear damper, tyre stiffness, grip coefficient, maximum drive and brake force, and maximum steering angle, plus a course selector. Changes apply at once. Settings that would break the physics (for example a wheel mode too stiff for the time step) are rejected with a message.

## What is on screen

- **3D view** in the chosen camera: the road with its edge lines and dashed centre line, the car, its tyres (spokes turn with the wheel spin), the spring and damper, and contact shadows.
- **Speed dial** (bottom right), **G-meter** (bottom centre-right), **pedals and steering** (bottom left).
- **Artificial horizon** and attitude text (top left).
- **Minimap** (top right), following the track, with bumps and potholes marked.
- **Corner status** (right): suspension compression (blue), tyre load (green), slip ratio (grey), and AIR for a wheel in the air.
- **Top strip**: time, distance, and the percentage of the course driven.

## The model

Ten rigid-body and wheel-vertical degrees of freedom, plus four wheel-spin degrees of freedom: 14 in total, which is the full design. The state has 24 values.

- **Chassis:** position, roll, pitch and yaw, body velocities, and body angular rates. Newton-Euler equations in the body frame, with diagonal inertia.
- **Suspension:** a spring with free length and a damper, between each attachment and its wheel.
- **Wheel vertical:** a spring and an optional damper to the road. The tyre cannot pull, so the wheel can leave the road and fall back to it.
- **Wheel spin:** the drive torque and the brake torque turn the wheel. The tyre friction reacts on the wheel through the rolling radius, so driving on a slippery surface spins the wheel and braking hard locks it.
- **Tyre (combined slip):** the slip ratio κ = (wheel rim speed − road speed) / road speed, and the slip angle α = atan2(lateral speed, |longitudinal speed| + 0.5). The forces are Cκ·κ and Cα·α, combined into one demand s, then limited by a friction circle with |F| = μ·Fz·tanh(s / (μ·Fz)). The force keeps the direction of the combined slip. Rolling resistance and aerodynamic drag act on the chassis.
- **Track:** a centreline made of straights and arcs, with surface features (bumps, potholes and ripples) given as height against distance along the track and lateral offset. Nearest-point lookup uses a grid; the search is exact.
- **Horizontal forces** act at the contact patch, so braking pitches the car nose down and cornering rolls it outward through the height of the centre of gravity.
- **Integration:** fixed-step RK4 at 1 ms, with a finite-value check. Time steps are checked against the stiffest wheel modes (vertical and spin).

Sign conventions: roll > 0 leans the car right; pitch > 0 points the nose down; yaw > 0 turns left; slip ratio > 0 means the wheel spins faster than the road speed.

## What is verified

Headless, 107 checks in three suites:

- `test_vehicle` (49): rotation and Euler-rate conversions; a car at rest stays at rest; the static front share of weight is close to lr/(lf+lr) and the body-frame pitch moment is zero; braking dives and loads the front; steering turns left and leans right; full throttle obeys Newton's second law; a rolling wheel has almost no slip, and the car slows only by rolling resistance and drag; driven rear wheels slip under throttle and the front do not; locked brakes give slip ratio −1 with the car still moving; a bump lifts the wheel that meets it; identical runs give identical results; invalid settings are rejected; a 20 s drive on the full course stays finite.
- `test_driving` (26): the controls ramp at their rates and cancel when both keys are held; the combined-slip tyre gives the linear slopes for small slip, saturates at μ·Fz for large slip, stays inside the friction circle, and gives nothing without load or slip.
- `test_road` (32): the centreline follows its straights and arcs; projection and the grid search are exact for points near the road; bumps and potholes are smooth, peak at their stated heights, and stay in their band; slopes match finite differences; the default course has corners and surface features; the loop circuit closes, has left and right turns, and includes speed bumps, potholes and ripples.

Found and fixed while testing:
- A near-standstill jump in the lateral tyre force, which made the car drift at rest. Fixed with a low-speed floor on the slip angle.
- A grid nearest-point search that was only approximate for points more than one cell from the road. It now expands ring by ring until the answer is provably the nearest.
- Test expectations that were wrong about the physics, not the model: the drive force is close to the available grip, so a driven wheel takes a moderate slip rather than spinning up; the front brakes do not lock with the normal brake sizing, because weight transfer raises their grip; a rolling car loses speed to drag too.

## Known open issue

One run in the window (throttle held from rest, then steering right into the first corner) showed a yaw rate of about −8 rad/s, which is a violent spin. I could not reproduce it headlessly with the same input sequence, which gave a stable understeer (yaw about −0.5 rad/s). Zig-zag stress tests at 12, 22 and 30 m/s keep the yaw rate at or below 2 rad/s, so this is not a numerical runaway, and one realistic spin-out appears at 30 m/s with a slow reversal. The window run is not explained yet. If it reappears, it needs investigating before the yaw dynamics are trusted.

## Limitations

- Rendering is a software projection onto ImGui draw lists (painter's algorithm), not a GPU pipeline. The scene is stylised.
- The tyre model is simplified: no tyre relaxation length, no aligning torque, no camber, and the slip curve is a tanh rather than a measured magic formula.
- Horizontal tyre forces go straight into the chassis at the contact patch. There is no suspension link geometry, so no roll-centre or anti-dive effect.
- Wheel angle is integrated from wheel spin for drawing only. It does not feed back into the physics.
- The physics costs about 0.35 ms per 1 ms step in a Release build (the road lookup dominates). That is fine for real time on a desktop, but it limits how much more could be added without optimisation.
- Parameters are illustrative for a small passenger car, not measured values.
- The car drives over a road that varies with its position on the track, but there is no grass friction or kerb physics: off the road the car stays on the same ground level.
- Tested on Windows and macOS, not yet tested on Linux.
- Euler angles are singular at pitch ±90°. The car never gets near that.

## Current Layout

    src/vehicle/Math.*            vectors, rotations, 3×3 solver
    src/vehicle/Parameters.*      car settings and validation (time-step limits for body and wheels)
    src/vehicle/Road.*            track centreline, features, projection, surface height and slopes
    src/vehicle/Tyre.*            combined-slip tyre forces
    src/vehicle/Rk4.h             fixed-step Runge-Kutta
    src/vehicle/VehicleModel.*    six-DOF chassis, four corners with wheel spin, static start, integration
    src/driving/DriverControls.*  smoothed keyboard controls
    src/game/Game.*               clock, fixed-step loop, courses, progress, minimap trail
    src/ui/Scene3D.*              six cameras; road, car, wheels and cabin drawn with ImGui
    src/ui/Hud.*                  speed dial, pedals, G-meter, attitude, minimap, track map, corner status
    src/ui/PauseMenu.*            setup sliders and course selector
    src/main.cpp                  window, OpenGL, ImGui, keys, cameras, main loop
    lib/glad/                     OpenGL loader (generated)
    tests/                        headless tests (test_vehicle, test_driving, test_road)

## Validation against a 1993 Mazda MX-5 (NA) 1.6

The car in the game is `vehicle::mazdaMx5Na1993()`. Build the tests-only (headless) configuration using the instructions for your platform above, then run `mx5_benchmark` from that build directory (`.\build-headless\mx5_benchmark.exe` on Windows, or `./build-headless/mx5_benchmark` on Linux and macOS).

### Where each value comes from

- **Published:** wheelbase 2265–2266 mm; front track 1410 mm, rear track 1428 mm; kerb weight 955–962 kg; 85 kW and 130–134 N·m; final drive 4.300; tyres 185/60 R14; turning circle 9.14 m.
- **Published test results (secondary sources):** 0–60 mph 8.9 s (Motor Trend), 9.2 s (Car and Driver), 8.6 s (Mazda claim); top speed 116–117 mph; 60–0 mph 134.9 ft (41.1 m, no ABS); lateral grip 1.05 g at 60 mph; quarter mile 16.0 s (Car and Driver, via the Forza wiki) and 17.1 s (Hotcars). These were collected from Wikipedia, the Forza wiki, and listing sites, not from the original magazine articles.
- **Estimates, not published:** the mass distribution, inertias, suspension rates and damping, tyre stiffness and cornering stiffness, brake force and balance, rolling resistance, drag area, and the driver's mass (75 kg). The gear ratios 3.760, 2.269, 1.556, 1.156 and 0.936 are approximate. I could not confirm them for the 1.6 NA M526 gearbox. The 1.8 NA is listed at 4.1:1 final drive, and the Australian gearbox has different ratios.
- **Modelled, not measured:** a 0.35 s drive interruption at each gear change.

### Results

Last run: 6 of 7 comparisons are inside their ranges. The one that is not is the 0–60 mph time.

| Manoeuvre | Simulated | Accepted range | Result |
|---|---|---|---|
| 0–60 mph | 8.46 s | 8.6 – 9.2 s | **FAIL** (0.14 s quicker than Mazda's claim) |
| Quarter mile | 16.7 s | 15.8 – 17.4 s | pass |
| Top speed | 187 km/h | 180 – 192 km/h | pass |
| Braking 60–0 mph | 41.1 m | 37 – 45 m | pass |
| Peak lateral g at 60 mph | 0.86 g | 0.80 – 1.1 g | pass |
| Turning radius (centre) at full lock | 4.2 m | 3.5 – 4.3 m | pass |

The ranges are the spans of the published values, not widened to suit the model. The 0–60 failure is a real discrepancy, and it's the most useful thing this comparison has found. Possible causes include the approximate gear ratios, the driveline efficiency, the absence of clutch slip at launch, and the grip assumed in first gear.

### What this does and does not establish

- It shows the model reproduces several published figures from published-range parameters, and it identifies one that it does not reproduce.
- It does not validate the handling. Peak lateral g and the turning circle are checks on tyre grip and geometry, but there is no measured understeer gradient, roll gradient, or steering response to compare against.
- It does not validate the suspension, which is estimated throughout.
- The published numbers come from secondary sources. The original Car and Driver and Motor Trend tests should be checked before anything is claimed beyond this comparison.

### What real validation needs

Logged data from a real MX-5 would allow a proper comparison. The useful logs are a GPS or IMU log of a 0–60 run and a braking run, a steady-state skidpad, a steering step, and wheel speeds if the car has them. Those would fit the existing manoeuvres directly, and they would replace the estimated suspension and tyre values with fitted ones.
