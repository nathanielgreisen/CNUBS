# Roadmap for Christmas Break: Dec 16 - Jan 5

## Week-by-week plan
Ordered from what needs to be done first to done last
### Dec 13th - 19th

- Backend
    - Add heading transition per spline [Y]
    - Condense heading files for clarity [Y]
    - Combine the robot model [Y]
    - Add ability to have different robot model for each robot [Y]
    - Ability to pass robot model settings to the frontend [Y]

- Frontend
    - Continue Flagging Tab [N]
    - Start Preferences Menu [N]

### Dec 20th - 26th

- Backend
    - Add ability to handle frontend flagging [Y]
    - Add ability to wait or slow down at specific times [N]
    - Reorganize files to clearly and cleanly pass between different files (traceability) [N]
    - Improve error correction use and descriptions [N]

- Frontend
    - Finish most of menu bar [N]
    - Continue Flagging Tab [N]

### Dec 27th - Jan 2nd

- Backend
    - Decipher which gaps and bugs actually exist in codebase from noteslist [Y]
    - Fix general TOPP-RA bugs [Y]
        - acceleration and timing smoothness [Y]
        - add limits validation during interval (instead of just endpoints) [Y]
    - Add wheel backlash and tuned transition speed to robot model [N]
    - Fix TVLQR corrections so they cannot exceed current limits [Y]
    - Account for differing weights on each motor (if center of gravity is not centered) [N]

- Frontend
    - Add Robot Model to Preferences Menu [N]
    - Finalize Flagging Tab [N]

### Jan 3rd - 10th

- Create optimal trajectory IDEA [N]
- Create optimized robot model [N]
- Verify optical offsets and scalar values [N]
- Create skills trajectory [N]
- Create match trajectory [N]

# Overall Autonomous Motion Subsystem plans
## Motion Backend TODO

- CNUBS [N]
    - Add ability to wait or slow down at specific times [N]

- TOPP-RA [N]
    - Add wheel backlash and tuned transition speed to robot model [N]
    - Improve error correction use and descriptions [N]

- TVLQR [N]
    - Account for differing weights on each motor (if center of gravity is not centered) [N]
    - Reorganize files to clearly and cleanly pass between different files (traceability) [N]

- Finished [Y]
    - Add heading transition per spline [Y]
    - Condense heading files for clarity [Y]
    - Add ability to handle frontend flagging [Y]
    - Add ability to have different robot model for each robot [Y]
    - Ability to pass robot model settings to the frontend [Y]
    - Decipher which gaps and bugs actually exist in codebase from noteslist [Y]
    - Fix general TOPP-RA bugs [Y]
        - acceleration and timing smoothness [Y]
        - add limits validation during interval (instead of just endpoints) [Y]
    - Combine the robot model [Y]
    - Fix TVLQR corrections so they cannot exceed current limits [Y]


## CNUBS Frontend TODO

- Flagging tab [N]
    - Move heading from pathing tab to flagging tab [N]
    - Add waiting flag [N]
    - Add V5 commands into export trajectory [N]
    - Clean up and improve UI menu [N]
    - Allow clicking on spline in FieldImage to add a new marker [N]
- Menu bar [N]
    - CNUBS [N]
        - About CNUBS [N]
        - Preferences [N] <i>see Preferences Menu section</i>
    - File [N]
        - New Project [N]
        - Open Project [N]
        - divider [Y]
        - Save Project [N]
        - Save Project As [N]
        - Open Recent [N]
        - divider [Y]
        - Exit [N]
    - Edit [N]
        - Undo [N]
        - Redo [N]
    - View [N]
        - Zoom In [N]
        - Zoom Out [N]
        - Fit to Window [N]
        - divider [Y]
        - Show/Hide Robot Footprint [N]
        - Show/Hide Snapping Grid [Y]
        - divider [Y]
- Preferences Menu [N]
    - Add robot model settings [N]
        - Add function to pass to backend[N]
    - Add robot size for robot outline [N]


## V5 Brain TODO
- Create optimal trajectory IDEA [N]
- Create optimized robot model [N]
- Verify optical offsets and scalar values [N]
- Create skills trajectory [N]
- Create match trajectory [N]
