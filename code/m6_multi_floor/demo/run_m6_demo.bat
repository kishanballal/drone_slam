@echo off
rem One-click M6 demo (GPS off): two-floor building with stairs. Floor 1 has a low ceiling and a
rem rubble pile, so the drone changes its flight height; it then finds the stairs, flies up along
rem them, maps floor 2, and pins 6 victims (3 per floor). 3D view: roof cut away, see-through at the end.
rem   run_m6_demo.bat        headless Gazebo (faster)
rem   run_m6_demo.bat gui    with the Gazebo window (for recordings)
set S=/mnt/c/Users/kisha/PROJECTS/automotive/code/m6_multi_floor/demo
wt -w new new-tab --title "1 setup+PX4" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab1_px4.sh %1 ; new-tab --title "2 M2b stack" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab2_stack.sh ; new-tab --title "3 height+stairs+victims" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab3_m6.sh ; new-tab --title "4 M6 mission" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab4_demo.sh
