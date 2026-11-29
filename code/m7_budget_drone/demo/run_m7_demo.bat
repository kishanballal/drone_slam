@echo off
rem One-click M7 demo: the Build C budget drone (2D LiDAR + depth camera, no 3D LiDAR),
rem GPS off. Explore, plan its own search route, turn at each stop, pin victims.
rem   run_m7_demo.bat        headless Gazebo (faster)
rem   run_m7_demo.bat gui    with the Gazebo window
set S=/mnt/c/Users/kisha/PROJECTS/automotive/code/m7_budget_drone/demo
wt -w new new-tab --title "1 setup+PX4" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab1_px4.sh %1 ; new-tab --title "2 M2b stack" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab2_stack.sh ; new-tab --title "3 camera 3D map+victims" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab3_camera.sh ; new-tab --title "4 M7 search" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab4_demo.sh
