@echo off
rem One-click M5 demo (GPS off): NEW rescue-site building with 3 walking people and 5 still victims.
rem The drone explores, tracks the people, keeps them out of its 3D map, plans its own search route
rem (M4) and pins the victims.
rem   run_m5_demo.bat        headless Gazebo (faster)
rem   run_m5_demo.bat gui    with the Gazebo window (for recordings)
set S=/mnt/c/Users/kisha/PROJECTS/automotive/code/m5_dynamic_world/demo
wt -w new new-tab --title "1 setup+PX4" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab1_px4.sh %1 ; new-tab --title "2 M2b stack" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab2_stack.sh ; new-tab --title "3 people+3D map+victims" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab3_m5.sh ; new-tab --title "4 M5 mission" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab4_demo.sh
