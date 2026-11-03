# CNUBS Path Editor

**CNUBS Path Editor** is a high-performance desktop engineering and debugging application for designing, inspecting, evaluating, saving, loading, and exporting two-dimensional quartic **CNUBS** (Clamped, Non-Uniform Basis Spline) paths tailored for a holonomic X-drive robot.

The application is built in **C++20** with **Qt 6 Widgets**, **Qt Graphics View Framework**, and **CMake**. The numerical computing core is completely decoupled from Qt GUI classes, enabling the spline math and trajectory generation algorithms to be compiled and reused directly on embedded robot microcontrollers or real-time robot controllers.

---

## Key Features

- **Mathematical Quartic Spline Engine ($p = 4$):**
  - Clamped non-rational B-spline with endpoint knot multiplicity $p + 1 = 5$.
  - Exact interpolation of endpoints: $C(u_{min}) = P_0$ and $C(u_{max}) = P_{N-1}$.
  - $C^3$ continuity across every simple interior knot.
  - De Boor evaluation using stack-allocated fixed storage (zero heap allocations in innermost loop).
  - Exact analytical derivatives for velocity $C'(u)$, acceleration $C''(u)$, and jerk $C'''(u)$.
  - Exact planar signed curvature $\kappa(u) = \frac{x'(u)y''(u) - y'(u)x''(u)}{(x'(u)^2 + y'(u)^2)^{3/2}}$ with near-zero speed detection.
  - Curve-preserving B-spline knot insertion using Boehm's algorithm.
- **Robot Arena Coordinate System (12 ft $\times$ 12 ft):**
  - Physical dimensions: $144\text{ in} \times 144\text{ in}$.
  - Mathematical orientation: Center at $(0, 0)\text{ in}$, $+x$ points right, $+y$ points UP.
  - $6 \times 6$ grid with $24\text{ in} \times 24\text{ in}$ tiles.
  - Grid lines at $\pm 72, \pm 48, \pm 24, 0\text{ in}$ with prominent major axes and coordinate labels.
  - Real-time cursor coordinates in field inches.
  - Out-of-bounds visual warnings and optional boundary snapping.
- **Knot Editing Modes:**
  - **Manual Non-Uniform:** Direct numerical editing of interior knots with validation enforcing strict ordering.
  - **Chord-Length Generated:** Non-uniform knots computed via control polygon chord accumulation and de Boor knot averaging (recalculated on demand).
  - **Open-Uniform Baseline:** Uniformly spaced interior knots for comparison and debugging.
- **Spline Inspection & Kinematics:**
  - Interactive parameter slider and fine numerical spinner.
  - Clicking near curve snaps inspector to nearest location via coarse sampling + 1D Golden Section search.
  - Real-time display of position, derivatives, unit tangent, heading angle ($\theta$), signed curvature, and accumulated/remaining arc length.
  - On-curve inspector marker and robot heading vector (independent of the geometric tangent).
- **Heading Sections (in the existing right sidebar):**
  - **Constant heading:** Hold the initial or inherited heading exactly.
  - **Tangent heading:** Follow the path tangent with an optional angular offset.
  - **Linear heading:** Interpolate heading linearly in `u` from the inherited start to a chosen end heading.
  - **Lock heading:** Face a fixed field point while moving.
  - Contiguous, editable `u` ranges with inherited boundary headings and undo/redo.
- **Trajectory Sampling & Export:**
  - Export $S$ intervals $\implies S + 1$ samples (both exact endpoints included).
  - Arc-length uniform sampling (via high-resolution cumulative arc-length inversion) or parameter uniform sampling.
  - Export formats: **CSV**, **JSON**, and **C++ header** (`struct PathPoint`, `inline constexpr std::array`).
  - One-click "Copy to Clipboard" and "Export to File...".
- **Undo/Redo Framework:**
  - Qt `QUndoStack` commands for dragging points, editing coordinates, inserting knots, adding/deleting points, and editing knots.
  - Mouse dragging records a single undo action upon mouse release.
- **Project Save & Load:**
  - Versioned JSON project format (`formatVersion: "1.1.0"`); older projects load with tangent heading.
  - Heading sections, angles, offsets, and target coordinates are saved with each spline.
  - Dirty tracking with unsaved changes confirmation prompts.

---

## Project Structure

```text
CNUBS/
├── CMakeLists.txt                 # Root CMake configuration
├── README.md                      # Documentation and build instructions
├── .gitignore                     # Git ignore rules
├── src/
│   ├── core/                      # Pure C++20 numerical core (zero Qt dependencies)
│   │   ├── Vec2.hpp               # 2D mathematical vector
│   │   ├── QuarticCNUBS.hpp       # Quartic CNUBS spline engine
│   │   ├── QuarticCNUBS.cpp       # de Boor evaluation, derivatives, curvature, Boehm insertion
│   │   ├── KnotGenerator.hpp      # Knot generation algorithms
│   │   ├── KnotGenerator.cpp      # Open-uniform, chord-length, normalization
│   │   ├── ArcLengthTable.hpp     # Arc-length numerical inversion table
│   │   ├── ArcLengthTable.cpp     # Arc-length table implementation
│   │   ├── SplineData.hpp         # Spline entity and display options
│   │   ├── SplineDocument.hpp     # Project document model
│   │   ├── SplineDocument.cpp     # Document lifecycle and spline list management
│   │   ├── ProjectSerializer.hpp  # Zero-dependency JSON serializer
│   │   ├── ProjectSerializer.cpp  # JSON parser and serializer
│   │   ├── ExportService.hpp      # Trajectory export service
│   │   ├── ExportService.cpp      # CSV, JSON, C++ code generation
│   │   └── FieldTransform.hpp     # Mathematical coordinate transforms & snapping
│   ├── gui/                       # Qt 6 Desktop UI
│   │   ├── UndoCommands.hpp       # QUndoCommand implementations
│   │   ├── ControlPointItem.hpp   # Interactive point handle
│   │   ├── ControlPointItem.cpp   # Point dragging and snapping
│   │   ├── SplinePathItem.hpp     # Antialiased adaptive curve graphics item
│   │   ├── SplinePathItem.cpp     # Polyline caching and rendering
│   │   ├── InspectorMarkerItem.hpp# On-curve inspector marker and tangent
│   │   ├── InspectorMarkerItem.cpp# Inspector rendering
│   │   ├── FieldScene.hpp         # QGraphicsScene representing the 12' x 12' field
│   │   ├── FieldScene.cpp         # Field background, grid, axes, labels
│   │   ├── FieldView.hpp          # QGraphicsView with zoom, pan, and fit
│   │   ├── FieldView.cpp          # Viewport interaction and aspect ratio
│   │   ├── SplineListPanel.hpp    # Left dock panel for managing multiple splines
│   │   ├── SplineListPanel.cpp    # Spline list actions
│   │   ├── ControlPointPanel.hpp  # Control points table and coordinate editors
│   │   ├── ControlPointPanel.cpp  # Control points UI
│   │   ├── KnotPanel.hpp          # Knot vector table, modes, and validation
│   │   ├── KnotPanel.cpp          # Knot panel UI
│   │   ├── InspectorPanel.hpp     # Kinematics and parameter inspector
│   │   ├── InspectorPanel.cpp     # Inspector UI
│   │   ├── ExportDialog.hpp       # Trajectory export dialog
│   │   ├── ExportDialog.cpp       # Export dialog UI and preview
│   │   ├── MainWindow.hpp         # Main application window
│   │   └── MainWindow.cpp         # Menu bar, toolbars, docks, and status bar
│   └── main.cpp                   # Application entry point with dark engineering theme
└── tests/
    ├── CMakeLists.txt             # Test suite CMake definition
    └── test_main.cpp              # 19 automated mathematical and serialization tests
```

---

## Build Instructions

### Prerequisites

- **C++ Compiler:** C++20 compliant compiler
  - macOS: Apple Clang 14+ or LLVM Clang 15+
  - Windows: MSVC 2019 / 2022 (v142 or v143 toolset)
  - Linux: GCC 11+ or Clang 14+
- **CMake:** Version 3.20 or newer
- **Qt 6:** Qt 6.4+ (Widgets, Core, Gui)

---

### macOS (Intel or Apple Silicon)

#### 1. Install Dependencies
```bash
# Install CMake and Qt 6 via Homebrew
brew install cmake qt@6
```

#### 2. Configure with CMake
If Qt 6 was installed via Homebrew, specify the `CMAKE_PREFIX_PATH`:
```bash
# For Apple Silicon:
cmake -B build -DCMAKE_PREFIX_PATH="/opt/homebrew/opt/qt@6" -DCMAKE_BUILD_TYPE=Release

# For Intel Mac:
cmake -B build -DCMAKE_PREFIX_PATH="/usr/local/opt/qt@6" -DCMAKE_BUILD_TYPE=Release
```

#### 3. Build the Application and Tests
```bash
cmake --build build --config Release
```

#### 4. Run the Automated Tests
```bash
ctest --test-dir build --output-on-failure
# Or directly run the binary:
./build/tests/cnubs_tests
```

#### 5. Run the Application
```bash
./build/CNUBSPathEditor.app/Contents/MacOS/CNUBSPathEditor
# Or open the bundle:
open build/CNUBSPathEditor.app
```

#### 6. Deployment with `macdeployqt`
After configuring the build, double-click `scripts/deploy_mac.command` in Finder or run:
```bash
./scripts/deploy_mac.command
```
This builds the application and creates the standalone disk image at `build/CNUBSPathEditor.dmg`.

To create a standalone macOS `.app` bundle with all required Qt frameworks:
```bash
/opt/homebrew/opt/qt@6/bin/macdeployqt build/CNUBSPathEditor.app -dmg
```

---

### Windows 10/11 (MSVC)

#### 1. Install Dependencies
- Install Visual Studio 2022 with **Desktop development with C++**.
- Install Qt 6 via the **Qt Online Installer** (e.g. Qt 6.6+ for MSVC 2019/2022 64-bit), or via **vcpkg**:
  ```cmd
  vcpkg install qtbase[widgets]:x64-windows
  ```

#### 2. Configure with CMake
For a **vcpkg** installation, use PowerShell and the vcpkg CMake toolchain. The following finds the vcpkg installation on your `PATH` and refreshes any previous configuration that did not find Qt:
```powershell
$vcpkgRoot = Split-Path (Get-Command vcpkg).Source
cmake --fresh -S . -B build -A x64 "-DCMAKE_TOOLCHAIN_FILE=$vcpkgRoot/scripts/buildsystems/vcpkg.cmake" -DVCPKG_TARGET_TRIPLET=x64-windows
```
`--fresh` requires CMake 3.24 or newer. With older CMake versions, use a new build directory instead.

For a **Qt Online Installer** installation, open **x64 Native Tools Command Prompt for VS 2022** and set the prefix to your actual Qt installation:
```cmd
cmake -B build -DCMAKE_PREFIX_PATH="C:\Qt\6.6.2\msvc2019_64"
```

Check that configuration prints `Qt 6 found: enabling GUI target 'CNUBSPathEditor'`. If Qt is not found, only the core library and tests are built; the GUI executable will not exist.

#### 3. Build
```cmd
cmake --build build --config Release
```

#### 4. Run the Automated Tests
```cmd
ctest --test-dir build -C Release --output-on-failure
# Or directly run the binary:
.\build\tests\Release\cnubs_tests.exe
```

#### 5. Run the Application
```cmd
.\build\Release\CNUBSPathEditor.exe
```

#### 6. Deployment with `windeployqt`
The executable needs the DLLs and Qt plugin subfolders beside it. Moving only `CNUBSPathEditor.exe` will cause missing-DLL or platform-plugin errors.

For a portable **vcpkg** release with the Visual C++ runtime included, run:
```powershell
powershell -NoProfile -ExecutionPolicy Bypass -File .\scripts\deploy_windows.ps1
```
This creates `build\CNUBSPathEditor-windows-x64.zip`. Extract the ZIP in the destination folder and run the executable inside the extracted `CNUBSPathEditor` folder. Keep that whole folder together. The script requires the x64 vcpkg Release build and Visual Studio C++ redistributable files.

To deploy Qt DLLs into your executable folder for distribution:
For **vcpkg**, run in PowerShell after building:
```powershell
$vcpkgRoot = Split-Path (Get-Command vcpkg).Source
& "$vcpkgRoot/installed/x64-windows/tools/Qt6/bin/windeployqt.exe" --release .\build\Release\CNUBSPathEditor.exe
```

For a **Qt Online Installer** installation:
```cmd
C:\Qt\6.6.2\msvc2019_64\bin\windeployqt.exe .\build\Release\CNUBSPathEditor.exe
```

These manual commands deploy into `build\Release`; copy that whole folder to move the application. Unlike the packaging script, manual deployment may require installing the Microsoft Visual C++ x64 Redistributable on the destination computer if `windeployqt` cannot locate Visual Studio. Missing translation catalogs do not prevent this English-language application from starting. The Direct3D 12 compiler warning does not affect the application's Qt Widgets graphics view.

---

## Editing Heading

Open the **Heading** tab beside **Knots** in the existing right-hand pane. Enter a value in **Split at u** and click **Split** to create a shared boundary. Select a row, choose its heading mode, and set the relevant values. **Section ends at u** moves the boundary between two sections; the next section starts there automatically. The final section always ends at the spline endpoint. Removing a section merges its range into its neighbor. Click the curve or scrub the inspector to preview the robot's heading; double-clicking a heading row inspects its start.

The modes appear in this order:

1. **Constant heading** holds one angle throughout its section. The first section has an editable initial heading; subsequent sections inherit the previous ending heading.
2. **Tangent heading** follows `atan2(y'(u), x'(u))` plus **Tangent offset**.
3. **Linear heading** uses `theta(u) = theta_start + (theta_end - theta_start) * (u - u_start) / (u_end - u_start)`. The first section's start angle is editable; later starts inherit their predecessor's endpoint so they cannot jump. Additional splits create more heading anchors.
4. **Lock heading** follows `atan2(target_y - y(u), target_x - x(u))`. Target coordinates are fixed field inches, not relative to the robot.

Angles use `0 deg = +X`, positive toward `+Y`, and shortest-angle interpolation across the wrap. Robot headings stay unwrapped internally and in exports, so a crossing of +/-180 degrees does not create a numerical jump. Geometric tangent and curvature fields remain independent of robot heading.

Entering Tangent or Lock from another section uses a short, displayed transition (at most `0.05` in `u`, or one quarter of the new section). The transition matches angle and its first two derivatives before settling into exact tangent/lock following. Constant remains exactly constant, and Linear remains exactly linear in `u`. Their joins may change `d theta / du`; the profile records these boundaries as **required stops** for future time planning, and the UI identifies them. This preserves exact mode definitions without pretending that uniform-`u` preview is a physically timed robot trajectory. No TOPP-RA calculations are performed.

Undefined headings (a zero tangent or a lock target on that section of the path) show a repair message and disable heading playback/export. Move the target or edit the path to resolve them. CSV, JSON, and C++ exports use the same heading evaluator as playback. You can still export geometry with the heading field unchecked.

The new controls use standard Qt widgets, scrollable layouts, and UTF-8 compilation on MSVC. On macOS, the app includes a version-scoped workaround for Qt's Cocoa selected-table-cell ownership regression ([QTBUG-149612](https://codereview.qt-project.org/c/qt/qtbase/+/765434)); it keeps accessibility enabled and does not modify the system Qt installation.

## Mathematical Implementation

### 1. Clamped Quartic B-Spline Definition
A quartic non-rational B-spline curve is defined by $N \ge 5$ control points $P_0, \dots, P_{N-1} \in \mathbb{R}^2$ and a non-decreasing knot vector $U = [u_0, u_1, \dots, u_{N+4}]$:
$$C(u) = \sum_{i=0}^{N-1} N_{i,4}(u) P_i, \quad u \in [u_4, u_N]$$

Clamping requires endpoint multiplicity $p + 1 = 5$:
$$U = [\underbrace{0, 0, 0, 0, 0}_{5\text{ knots}}, v_1, v_2, \dots, v_{N-5}, \underbrace{1, 1, 1, 1, 1}_{5\text{ knots}}]$$
where $0 < v_1 < v_2 < \dots < v_{N-5} < 1$ are strictly increasing simple interior knots.

### 2. De Boor Evaluation
For parameter $u \in [u_k, u_{k+1})$ within active span $k \in [4, N-1]$, only 5 control points $P_{k-4}, \dots, P_k$ have non-zero support. The curve point is evaluated via the de Boor recurrence:
$$d_j^{[0]} = P_{k - 4 + j}, \quad j = 0, \dots, 4$$
$$d_j^{[r]} = (1 - \alpha_j^{[r]}) d_{j-1}^{[r-1]} + \alpha_j^{[r]} d_j^{[r-1]}, \quad r = 1, \dots, 4, \quad j = 4, \dots, r$$
where
$$\alpha_j^{[r]} = \frac{u - u_{j + k - 4}}{u_{j + 1 + k - r} - u_{j + k - 4}}$$
The final evaluated point is $C(u) = d_4^{[4]}$. Fixed-size stack storage (`std::array<Vec2, 5>`) is used to ensure zero heap allocations during evaluation.

### 3. Exact Analytical Derivatives
The derivative of a degree $p$ B-spline curve is a B-spline curve of degree $p-1$:
$$C'(u) = \sum_{i=0}^{N-2} N_{i+1, 3}(u) Q_i, \quad Q_i = \frac{4}{u_{i+5} - u_{i+1}} (P_{i+1} - P_i)$$
Higher derivatives $C''(u)$ (degree 2) and $C'''(u)$ (degree 1) are computed by differentiating the control points sequentially. Each derivative is evaluated using the local de Boor algorithm.

### 4. Signed Planar Curvature
$$\kappa(u) = \frac{x'(u) y''(u) - y'(u) x''(u)}{(x'(u)^2 + y'(u)^2)^{3/2}}$$
When speed $\|C'(u)\| < 10^{-6}\text{ in/u}$, the curvature is safely reported as 0 rather than dividing by zero.

### 5. Curve-Preserving Knot Insertion (Boehm's Algorithm)
Inserting a new knot $\hat{u} \in [u_k, u_{k+1})$ creates a new knot vector with $\hat{u}$ inserted between $u_k$ and $u_{k+1}$, and updates control points to $Q_0, \dots, Q_N$ ($N+1$ points):
$$Q_i = \begin{cases} P_i, & i \le k - 4 \\ (1 - \alpha_i) P_{i-1} + \alpha_i P_i, & k - 3 \le i \le k \\ P_{i-1}, & i \ge k + 1 \end{cases}$$
where $\alpha_i = \frac{\hat{u} - u_i}{u_{i+4} - u_i}$. This preserves the exact curve shape everywhere while providing an additional local control point for subsequent editing.

---

## Coordinate Transformations

The application uses mathematical field coordinates internally:
- Field center is $(0, 0)\text{ in}$.
- Width $= 144\text{ in}$, Height $= 144\text{ in}$.
- Top-Right corner: $(+72, +72)\text{ in}$.
- Bottom-Left corner: $(-72, -72)\text{ in}$.
- Positive $x$ points right; positive $y$ points UP.

The transformation to Qt scene coordinates (where $y$ increases downwards) is encapsulated entirely in `FieldTransform`:
$$\begin{pmatrix} x_{scene} \\ y_{scene} \end{pmatrix} = \begin{pmatrix} x_{field} \\ -y_{field} \end{pmatrix}, \quad \begin{pmatrix} x_{field} \\ y_{field} \end{pmatrix} = \begin{pmatrix} x_{scene} \\ -y_{scene} \end{pmatrix}$$
This prevents sign-inversion bugs and guarantees exact bidirectional mapping.

---

## Automated Test Suite

The test suite in `tests/test_main.cpp` executes 19 automated tests:

1. Minimum valid control-point count is five.
2. Knot-count formula is enforced ($N + 5$).
3. Clamped curve starts exactly at the first control point.
4. Clamped curve ends exactly at the last control point.
5. Partition of unity for the quartic basis ($\sum N_{i,4}(u) = 1$).
6. Moving one control point only affects its local support ($[u_i, u_{i+5})$).
7. Non-uniform knot vectors evaluate correctly.
8. Invalid unordered knots are rejected.
9. Invalid endpoint multiplicity is rejected.
10. First, second, and third analytic derivatives agree with finite differences.
11. Straight-line control points produce a straight curve.
12. Knot insertion preserves the curve within numerical tolerance.
13. Parameter sampling returns $S + 1$ points.
14. Arc-length sampling includes both exact endpoints.
15. Save/load round-trip preserves project data.
16. CSV, JSON, and C++ exports contain the expected sample count.
17. Field-to-screen and screen-to-field transformations are exact inverses.
18. Top-right field corner maps to $(+72, +72)$.
19. Bottom-left field corner maps to $(-72, -72)$.
