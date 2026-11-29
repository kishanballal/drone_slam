@echo off
rem One-click M8 demo: the Build D camera-only drone (depth camera + flow sensor, NO LiDAR),
rem GPS off. Explore, plan its own search route, turn at each stop, pin victims.
rem   run_m8_demo.bat        headless Gazebo (faster)
rem   run_m8_demo.bat gui    with the Gazebo window
set S=/mnt/c/Users/kisha/PROJECTS/automotive/code/m8_camera_only/demo
wt -w new new-tab --title "1 setup+PX4" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab1_px4.sh %1 ; new-tab --title "2 camera stack" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab2_stack.sh ; new-tab --title "3 3D map+victims" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab3_camera.sh ; new-tab --title "4 M8 search" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab4_demo.sh
