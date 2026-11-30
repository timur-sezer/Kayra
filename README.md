# KAYRA

KAYRA is a desktop ground control station for drones. It connects to PX4/ArduPilot over MAVLink (via [MAVSDK](https://mavsdk.mavlink.io/)), shows live flight data and plans missions. Built with C++17, [Dear ImGui](https://github.com/ocornut/imgui), GLFW and OpenGL.

![Flight tab](docs/flight_tab.png)

![Mission Plan tab](docs/mission_plan_tab.png)

## Features

- **Flight:** gauges (attitude, altitude, compass, roll, airspeed, vertical speed), live map, 3D aircraft view, telemetry panels and a terminal.
- **Vehicle commands:** arm/disarm, takeoff, land, return to launch, hold, start mission.
- **Mission Plan:** edit missions on a map or in a node editor, upload/download, export to QGroundControl `.plan` JSON.
- **Simulate:** preview the plan with a ghost plane, or fly it in the bundled `kayra-sim` simulator.
- **Settings:** dark/light themes, UI scale, map tiles, mission defaults. Everything is saved automatically.

## Build

Requirements: CMake 3.12+, a C++17 compiler, GLFW, OpenGL 3.2+, libcurl. MAVSDK 3.x/4.x is optional (needed to connect to a vehicle). ImGui, imgui-node-editor, GLAD and stb_image are bundled in `dependencies/`.

### macOS

```bash
brew install cmake glfw mavsdk
cmake -S . -B build && cmake --build build -j
./build/KAYRA
```

### Linux (Ubuntu)

```bash
sudo apt install build-essential cmake libglfw3-dev libgl1-mesa-dev libcurl4-openssl-dev zenity
# MAVSDK: install the .deb for your system from https://github.com/mavlink/MAVSDK/releases
cmake -S . -B build && cmake --build build -j
./build/KAYRA
```

### Windows

Install Visual Studio 2022 (C++ workload), get `glfw3` and `curl` with [vcpkg](https://vcpkg.io), and extract MAVSDK's Windows release to `C:\mavsdk`. Then:

```bat
cmake -S . -B build -DCMAKE_TOOLCHAIN_FILE=C:/vcpkg/scripts/buildsystems/vcpkg.cmake -DCMAKE_PREFIX_PATH=C:/mavsdk
cmake --build build --config Release
copy C:\mavsdk\bin\mavsdk.dll build\Release\
```

### Docker

`docker build -t kayra .` builds an Ubuntu image with all dependencies (Linux host with X11).

## Connect

Enter a URL in the **Connection** window (Flight tab) and press **Connect**, or pass it on the command line:

| Source | URL |
| --- | --- |
| PX4 SITL | `udpin://0.0.0.0:14540` (default) |
| GCS port | `udpin://0.0.0.0:14550` |
| Telemetry radio | `serial:///dev/ttyUSB0:57600` or `serial://COM3:57600` |

### No drone? Use the simulator

```bash
./build/kayra-sim          # fake vehicle that flies a demo mission
./build/KAYRA              # connect with the default URL
```

Or plan a mission and press **Simulate → Fly in kayra-sim** in the Mission Plan tab. KAYRA starts the simulator, uploads the plan and flies it. `kayra-sim --manual` waits on the ground for your commands.

## Tips

- **Windows** menu (top bar): show/hide windows and **Reset layout**. Drag tabs to rearrange; the ▼ button hides a tab bar.
- **Map:** with *Editing: ON*, click to add waypoints and drag to move them.
- **Node editor:** drag from a node's right dot to another node's left dot to reorder; right-click to add items.
- **3D View:** drag to orbit, scroll to zoom. Put your own model in `assets/aircraft.obj` (facing -Z, Y up).
- Settings are stored in `~/Library/Application Support/KAYRA/` (macOS), `~/.config/KAYRA/` (Linux) or `%APPDATA%\KAYRA\` (Windows).

## Troubleshooting

| Problem | Fix |
| --- | --- |
| CMake can't find `glfw3` / `CURL` | Install the development packages listed above. |
| `MAVSDK not found` warning | Install MAVSDK, delete `build/` and configure again. |
| Build fails after moving the folder | Delete `build/` and configure again. |
| Stays on *Connecting...* | Check that the vehicle/simulator sends to that port and no other app uses it. |
| Map stays grey | Tiles need internet the first time; errors show in the Terminal. |

## Acknowledgements

[Dear ImGui](https://github.com/ocornut/imgui), [imgui-node-editor](https://github.com/thedmd/imgui-node-editor), [MAVSDK](https://github.com/mavlink/MAVSDK), [GLFW](https://www.glfw.org/), [GLAD](https://github.com/Dav1dde/glad), [stb_image](https://github.com/nothings/stb), [Open Sans](https://fonts.google.com/specimen/Open+Sans). Map data © [OpenStreetMap contributors](https://www.openstreetmap.org/copyright), imagery © Esri.

## License

See [LICENSE](LICENSE).
