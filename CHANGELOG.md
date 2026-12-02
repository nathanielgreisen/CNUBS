# Changelog

## Unreleased

- Smoothed TOPP-RA trajectory timing to connect acceleration across intervals, limit wheel jerk, and start/end at zero acceleration.
- Rechecked wheel speed, acceleration, jerk, and feedforward voltage after smoothing; kept the existing path and feedforward coefficients.
- Aligned trajectory endpoints to the export sample period and removed braking voltage from the final stopped sample.
- Added motion continuity, randomized trajectory, binary export, and robot playback regression checks.

## 1.1.1

- Changed C++ SD Card option to Binary SD Card in the export menu
    - This heavily increases efficiency in both file size and the size of the program needed to decode the binary. This is also needed due to the fact that when reading a .cpp file, an sd card reader is required to read that as a .txt file and parse individual data. By making it binary, we are just making it more efficient overall.
    - Additionally, a binary preview was added. This includes both the binary and a short explanation on what it means. The explanation doesnt appear in the final .bin though.
- Adjusted driveSettings values to be more accurate to the robot, and ensured that TOPP-RA worked on its own
- Added separate tabs for path creating and creating flags at u-values.
- Additional code cleanup and memory efficiency

## 1.1.0

- Added a menu bar, though most sections are not fully implemented.
    - The only implemented parts are the Help section, and the Export Trajectory Page.
- Implemented tangent and locking heading modes
    - When creating tangent or locking headings, it creates a intermediary linear heading to transition from the last heading mode to the current
    - When creating a locking heading and having that specific row selected, a movable point is rendered on the field to allow for quick heading lock changes
- Added the Export Trajectory Menu
    - Users can input the name of the trajectory, the current version, the total number of samples, and the export format type.
        - The three export options are C++ SD-Card (Recommended), C++ Raw, and JSON. If the user selects C++ SD-Card, the program automatically finds an sd card connected to the computer, and uploads directly without prompting the user. With C++ Raw or JSON, it prompts the user to choose the exact location to place the C++ or JSON file.
- Added updated TOPP-RA computation steps for our nine-step theory system
    - Added trajectory table that returns final timestamps, nominal robot state, and all eight motor voltages for specific intervals 
    - Optimized derivative evaluations and system calculations by reusing precomputed values across the system instead of computing them for every function that required it
    - Added calculation validation to validate inputs, computations, and final results
    - Added heading continuity handling for output tables
    - Reorganized TOPP-RA file structure for clarity and consistency

## 1.0.0

- Initial packaged release of the CNUBS Path Editor for Windows and macOS.
