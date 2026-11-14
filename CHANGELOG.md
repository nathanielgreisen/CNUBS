# Changelog

## 1.0.1

- Added a menu bar, though most sections are not fully implemented.
    - The only implemented parts are the Help section, and the Export Trajectory Page.
- Implemented tangent and locking heading modes
    - When creating tangent or locking headings, it creates a intermediary linear heading to transition from the last heading mode to the current
    - When creating a locking heading and having that specific row selected, a movable point is rendered on the field to allow for quick heading lock changes
- Added the Export Trajectory Menu
    - Users can input the name of the trajectory, the current version, the total number of samples, and the export format type.
        - The three export options are C++ SD-Card (Recommended), C++ Raw, and JSON. If the user selects C++ SD-Card, the program automatically finds an sd card connected to the computer, and uploads directly without prompting the user. With C++ Raw or JSON, it prompts the user to choose the exact location to place the C++ or JSON file.

## 1.0.0

- Initial packaged release of the CNUBS Path Editor for Windows and macOS.