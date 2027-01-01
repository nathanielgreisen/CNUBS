# Changelog

## 1.2.2

- Added heading transitions to the backend
    - The frontend is able to pass ranges of different heading types in a single spline and the backend applies those heading types and creates smooth transitions between them.
- Combined the robot model into one centralized place 
    - Now TOPP-RA and TVLQR can access the same settings together.
    - The backend now supports the frontend to pass robot/drive settings into the backend.
    - The backend now has individual robot configurations for both big and small robots. 
- Fixed mid-segment constraint checks. Instead of only checking the constraints at the endpoints of a constant number of intervals per spline, the system now creates a dynamic grid based on the shape and length of the spline to create nonuniform intervals that are then checked within the interval and at the endpoints. 
- Added "About" menu, where users can view current version and see some basic links
- Added backend ability to handle function flagging which returns the specific functions for each interval requested in getSamples()

## 1.2.1

- Improved robot model
- Added 8x8 TVLQR correction cost matrix to export trajectory, which is used in applying robot constraints to TVLQR voltage requests.
    - Due to this additional data being passed in the export menu, all three exports have changed marginally, mainly the binary. We have switched the magic header to "TRJ2" to show version 2 of this system, and it now contains 126 floats per sample to include the extra space
- V5 function names and arguments are now editable in the flagging tab, though it is still not implemented into exporting in any fashion.
- The exact numbers that are now exported are no longer rounded.
    - This is due to some values being well below the original 0.001 marker, and thus we wanted to include it. We are unsure if this will make an actual difference in motors, but in correction cost and feedback gain matrix calculations, it very well could. 
    - The export menu preview will still show rounded data though, and this is mainly just for code cleanliness. On export, all data will be unrounded.
- Added Linux build, Ubuntu 24.04 LTS x86-64

## 1.2.0

- Added FieldImage to globals.py
    - This improves codebase cleanliness by instead of forcing the original fieldImage variable to be passed around between every file, there is just a single, main reference in globals.py. 
- Implemented TVLQR
    - Feedback gain is now exported alongside the other data which is used for error handling.
    - The final sample is entirely 404s to mark that it does not exist, which is something that users will have to handle on their own in the V5 code. 404 should NOT be used as a correct feedback gain, because it could break things.
- Creating any control point makes the current selected control point that new control point.
- Improved control point algorithm efficiency, so everything should look a lot smoother.
    - This was done by both removing redundancy of code and making the result in the left sidebar not fully update every instant a control point is moved.

## 1.1.2

- Added Intel Mac build, available as CNUBS-1.1.2-macos-x86_64.dmg. This build is NOT tested fully, but it should still work the same. Report any errors to the issues page. This build will exist in all future changes.

## 1.1.1

- Changed C++ SD Card option to Binary SD Card in the export menu
    - This heavily increases efficiency in both file size and the size of the program needed to decode the binary. This is also needed due to the fact that when reading a .cpp file, an sd card reader is required to read that as a .txt file and parse individual data. By making it binary, we are just making it more efficient overall.
    - Additionally, a binary preview was added. This includes both the binary and a short explanation on what it means. The explanation doesnt appear in the final .bin though.
- Adjusted driveSettings values to be more accurate to the robot, and ensured that TOPP-RA worked on its own
- Added separate tabs for path creating and creating flags at u-values.
    - This is very unfinished, there is no additional content here. All functions are still currently in the pathing tab.
- Additional code cleanup and memory efficiency

## 1.1.0

- Added a menu bar, though most sections are not fully implemented.
    - The only implemented parts are the Help section, and the Export Trajectory Page.
- Implemented tangent and locking heading modes
    - When creating tangent or locking headings, it creates an intermediary linear heading to transition from the last heading mode to the current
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
