# Setting up the repository
First, set up the repository on your own computer. In the directory where you want to keep your local copy of the repo, run

`git clone https://github.com/JiongruiHu/El2425_Automatic_Control_Group1.git .`

# Making changes
Ensure that your local copy is up to date

`git pull origin master`

Next, make your changes. Make sure that they are made in the correct file! For instance, all files relating to the trajectory following subproject are located in (root)/src/low_level_interface/src.

To commit your changes, run

`git commit -a -m "(Your commit message here)"`

To push them to master branch, run

`git push origin master`

# Running the new code on the robot
To run the code on the robot, first ssh into it with

`ssh nvidia@11.0.1.5`

You need to ensure that the new changes are updated to the robot. To do this, run

`git pull origin master`

That should do it! Remember to run `catkin_make` from the ~/catkin_ws directory whenever you have added a new executable file.