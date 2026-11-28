@echo off
rem Fly the drone in ANYONE'S Gazebo building (GPS off): explore, 2D + 3D map, own search route,
rem victims pinned (if you place some). Their world file is never changed.
rem   run_custom_world.bat WORLD_FILE "x,y" ["x,y,lying/x,y,sitting"] [gui]
rem   WORLD_FILE : a name inside code\m5_dynamic_world\custom_worlds\  or a full path (.sdf/.world)
rem   "x,y"      : free spot in THEIR world where the drone takes off (keep 0.8 m from walls)
rem   victims    : optional, our victim models dropped at those spots ( / between victims)
rem Example (sample office):
rem   run_custom_world.bat sample_office.sdf "4,4" "17,6.5,lying/11,1.5,sitting/2,16.3,lying/5.8,14.5,sitting" gui
rem Results: automotive\media\custom\<world name>\
set S=/mnt/c/Users/kisha/PROJECTS/automotive/code/m5_dynamic_world/demo
wt -w new new-tab --title "1 custom world+PX4" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab1_custom.sh "%~1" "%~2" "%~3" "%~4" ; new-tab --title "2 M2b stack" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab2_stack.sh ; new-tab --title "3 3D map+victims" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab3_m5.sh ; new-tab --title "4 mission" wsl.exe -d Ubuntu-24.04 -- bash %S%/tab4_demo.sh
