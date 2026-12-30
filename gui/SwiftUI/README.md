# The macOS app

The app's window around the simulation engine, in SwiftUI. `tools/build-macos.sh` builds it, `tools/test-macos.sh` runs its checks.

| Folder | What is in it |
|---|---|
| `app/` | the application: its windows, menu commands, settings and what the main window remembers |
| `screens/` | what fills a window or a sheet: the main window, its screens, the session setup, the details window |
| `panels/` | parts of screens: the dock and its consoles and analyzer, the robot column, chips and tiles |
| `map/` | the robot's own map and the scanner's rays: views, windows and menu |
| `scene/` | the scene in 3D: loading, camera, drawing |
| `mechanics/` | the robot in 3D: meshes, moving parts, studio |
| `drawing/` | small drawing calls and colours for canvases |
| `session/` | the run and its data, without views: the handle on the session of `gui/shared`, what the window shows of a run, readings, recordings, descriptions |
| `Tests/` | the checks |
