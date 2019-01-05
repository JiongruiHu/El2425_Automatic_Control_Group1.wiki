Welcome to the El2425_Automatic_Control_Group1 wiki!
![logic diagram](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/automatic%20control.jpg)
The location of the vehicle is detected by the motion cameras placed inside the lab and are pulled by subscribing to the pose-"SVEA1/odom", Odometry.
### Interfacing the vehicle to lab environment
commands to run before running the controller.Connect to SML lab server-_ssh nvidia@11.0.1.5__Password: Nevada
Connect to your vehicle getting mocap data via: roslaunch low_level_interface SVEA1.launch

# Path Following functionality
The aim is to follow a particle predefined path which is made generation and combination of points. 

(Path_points.py does this task).The Arena is 4x4m hence we have taken 36 points

* 1.'circle' returns x,y value in circle with radius 1m, from the origin.
* 2.'Linear'takes initial (x0,y0 )(-1,1) and final point x,y(1,1) the distance b/w these points is our path.
* 3.'Ellipse'the major is 1m and minor axis is 0.5m, gives points in line space from -pi to pi.

# Path Following in a square
## Generating points on Square path
The X-axis Minimum and Maximum are defined -1 and 1.5 respectively. Similarly, for Y-axis Minimum and Maximum are defined -1.8 and 1.5. This defines the Rectangle,25 points are generated in each axis and passed on to pure-pursuit algorithm to move the vehicle in this rectangle.
## Finding the closest point in Rectangular path from the current location
```def closest_point():
  global xr,yr,path
  closest=dist((xr,yr),path[0])
  point=0
  for i in range(0,len(path)):
    distance=dist((xr,yr),path[i])
    if(distance<closest):
      closest = distance
      point=i
```
This closest point becomes the current point then passed on to pure-pursit algorithm to move the vehicle in this rectangle.
## Task 1 For Demonstration
A challenging predefined path is given to run, path points are saved in a csv file and pulled by the pure pursuit algorithm to run the vehicle in the following track. 
```
savetxt("/home/nvidia/El2425_Automatic_Control_Group1/planned_path.csv", array(self.path), delimiter=",")

```

### Adding speed control
In order for the smooth turning of the vehicle around the corners, the vehicle must be slowed down, therefore, a speed control function is also added.
``` 
def __choose_speed(self, phi):
        max_speed = 20
        min_speed = 20
        min_ang = pi / 48
        max_ang = pi / 6
        if abs(phi) < min_ang:
            speed = max_speed
        elif abs(phi) > max_ang:
            speed = min_speed
        else:
            speed = max_speed - (max_ang - min_ang) * (max_speed - min_speed)
       return speed
```

## PurePursit Tracking
 It computes the angular command that moves the Vehicle from its current position to reach some look-ahead point in front of the Vehicle. The linear velocity is constant=10. The LookAheadDistance decides how far the look-ahead point is placed.
The look-ahead distance is how far along the path the vehicle should look from the current location to compute the angular commands. A small LookAheadDistance will cause your vehicle to move quickly towards the path.

![Geometry of the pure pursuit algorithm](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/Geometry-of-the-pure-pursuit-algorithm.jpg)


Subscribing to ROS-SVEA1/odom, odometry gives us initial vehicle pose controller
The iteration is run while the self-path points are not empty or it hasn't reached the goal.
the heading is the initial angular pose.L is length between front and rear tyre=0.32,ld is the distance between initial pose from mocap and initial self-goal,Des_heading  gives us the desired angle to move in curve,phi is the difference between des_heading and current heading which gives us the curve 2sin(phi)/ld,desired phi now becomes arctan(L¤curve)
_logic: if des is more then 45_
_make phi 45_
_if des_phi is less then -45 make it -45._
_else make phi=des phi_
repeat this iteration till x,y reaches the goal within the tolerance level set by the user,in our case it is 0.1
```
des_heading = arctan2((yg - yr), (xg - xr))
    ld = dist((xr,yr),(xg,yg))
    headErr = des_heading - current_heading
    if headErr > pi:
        headErr = -2 * pi + headErr
    if headErr < -1 * pi:
        headErr = 2 * pi + headErr
    curv = 2 * sin(headErr) / ld
    des_phi = arctan(0.32 * curv)
```
```

if headErr > pi/2 or des_phi > pi/4:  # or 100
        phi = pi/4
    elif headErr < -pi/2 or des_phi < -pi/4:  # or -100
        phi = -pi/4
    else:
        phi = des_phi
    print('real phi',(phi*180/pi))
    steer= -1*int(100/(pi/4)*phi)
```
The steer is published out on ROS.

# E-Stop Functionality
The vehicle should stop immediately if it encounters an obstacle in front of it. (1 meter ahead of vehicle nose is the threshold, the field of vision range is (pi-pi/6).
## Lidar
The lidar gives us min and max angle of vision, correspondingly to each index the max value of the range is 12m, if the response is more then 12m. It gives us inf. Code login checks the EStop variable to be zero if lidar is ON, Once its on and encounters range to be less then threshold. Speed is updated to -10. Once it is removed speed takes back to the course of the original speed.
The code is incorporated with pure pursuit path planning with speed controller.

# Parallel parking functionality

## Rectangular path following and detection or integration with parallel parking
The vehicle runs into a rectangular path from any current location inside the lab, as described above in this document.The lidar looks for an obstacle(vehicle) ,and turn the boolean value(detected) true if it has found the vehicle.
```
def obstacle_detected(angles,ranges):
    global DETECTED, Estop, WAITING_FOR_START
    threshold_dist = 0.4
    none_detected = True
    for i in range(len(angles)):
        if abs(angles[i]) < pi/6:
            if ranges[i] < threshold_dist:
                Estop = 1
        if abs(angles[i] - pi/2) < pi/20:
            if ranges[i] < threshold_dist:
                if not WAITING_FOR_START:
                    DETECTED = True
                else:
                    none_detected = False
    if none_detected:
         WAITING_FOR_START = False
```
## Aligning the vehicle in parallel to parking vehicle.
We often see that the starting location in order to implement the parallel parking is very important, hence its important to align with respect to the parked vehicle. If the vehicle is moving in X-axis, if it's moving in positive x it decreases the location by 1 and if it's moving in negative x-direction it increases the location by 1,it is similar in Y axis.
```
x,_y = path[current_point]
                _x1,_y1 = path[(current_point+1)%NPOINTS]
                if(_x == _x1):
                    if(_y < _y1):
                        point=[xr,_y-1]
                        _point = point
                    elif(_y > _y1):
                        point=[xr,_y+1]
                        _point = point
                elif(_y == _y1):
                    if(_x < _x1):
                        point=[_x-1,yr]
                        _point = point
                    elif(_x > _x1):
                        point=[_x+1,yr]
                        _point = point
```
once its detected and alligned the next phase is to detect the parking space.
## Finding the parking space
The basic idea is detect the corners on the vehicles parked inorder to find the parking spot.In other words,look for the range value of lidar once the parking is activated,it will be constant while its detecting the vehicle(First corner) and then decrease when there is parking gap and again increase when next parellel vehicle is detected(Second corner).Therfore  we use this angles of these corner detections to move the vehicle in reverse or forward parking.if the gap is between 0.7 and 1.2m  then reverse park otherwise forward park if more then 1.2m. 
![Parking Gap](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/48383157_329143521270301_7044843059569229824_n.jpg)

## Changing lane
It is important to have certain outward distance from the parking spot as it affects parking, the vehicle Changes a linear path to another in a certain outward distance away.
```
 def change_lane(self, parallell_distance, outward_distance):
        initial_p_dist = 0.2
        xr, yr, __ = self.__find_current_position()
        heading = arctan2(self.path[1][1]-self.path[0][1], self.path[1][0] - self.path[0][0])
        x_init = initial_p_dist * cos(heading) - outward_distance * sin(heading)
        y_init = initial_p_dist * sin(heading) + outward_distance * cos(heading)
        x_distance = parallell_distance * cos(heading) - outward_distance * sin(heading)
        y_distance = parallell_distance * sin(heading) + outward_distance * cos(heading)
        x_start, y_start = xr + x_init, yr + y_init
        x_goal, y_goal = xr + x_distance, yr + y_distance
        self.path = adjustable_path_points("linear", (x_start, y_start), (x_goal, y_goal))
```
## Parallel parking
Based on the distance of the parking space forward and reverse parking is decided.
  #if the car back parked, then it should use the same path it parks
    # if the car forward parked, then it should drive backwards as close as possible to
    # the car behind , then follow a path generated by backwards parking function.
## Reverse parking
The  vehicle stops at the edge of second corner at a certain outward distance then arctan function is used to generate a reverse arctan path which parks the vehicle backwards,the angle is then corrected and vehicle moves a certain distance forward close to the second vehicle.
```
 def parallell_parking_backwards(self):
        self.preparing_to_park = False
        self.going_backwards = True
        rospy.sleep(1.0)
        xr, yr = self.car_pose.pose.pose.position.x, self.car_pose.pose.pose.position.y
        print("Planning path...")
        #savetxt("/home/nvidia/catkin_ws/obs_without.csv", self.obs_list, delimiter=",")
        self.path = adjustable_path_points("parking", self.Atan_start, heading=self.pp_heading)
        self.pp_path = copy(self.path)
        print("Building path...")
        #self.path = steerings
        self.ld = 0.35
        self.change_to_reversed()
        self.__pure_pursuit()
        self.parked = False
```
![reverse parking representation](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/46498321_529978290746772_454173932350603264_n.png)
## Forward parking
The vehicle moves forward into the parking space,alligns into the parking space turns the steering angle once it reaches the parking space and then moves backward.
![forward parking](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/48266716_272348343429046_3524006510155792384_n.png)
```
def parallell_parking_forwards(self):
        self.going_backwards = False
        self.going_forwards = True
        rospy.sleep(1.0)
        xr, yr, __ = self.__find_current_position()
        outward_distance = -0.15
        parallell_distance = -0.2
        x_goal = self.pp_corner[0] + parallell_distance * cos(self.pp_heading) - outward_distance * sin(self.pp_heading)
        y_goal = self.pp_corner[1] + parallell_distance * sin(self.pp_heading) + outward_distance * cos(self.pp_heading)
        self.path = adjustable_path_points("linear", (xr, yr), goal=(x_goal, y_goal))
        print("Building path...")
        # self.path = steerings
        self.ld = 0.25
        self.change_to_forward()
        self.__pure_pursuit()
```

## Leaving the parking space and joining the path
This function is used to leave the parking space after a certain time.This is done using adjustable path function based on the goal position which heading (which is based distance ranges).
Once it comes out of the parking space it rejoins the the rectangular path again,which is described in the text above.
```
 def leave_from_parking(self, howparked):
        #preprocess the scan data, take away the inf datas
        self.doing_forward_parking = False
        self.has_parking_spot = True
        data = self.scan
        filtered_ranges, filtered_angles = [], []
        ranges = data.ranges
        angles = arange(data.angle_min, data.angle_max + data.angle_increment, data.angle_increment)
        for i in range(len(ranges)):
            if ranges[i] < 12:
                filtered_ranges.append(ranges[i])
                filtered_angles.append(angles[i])
        xr, yr, heading = self.__find_current_position(reversed=False)
        idx_minangles = argmin(abs(array(filtered_angles)+(heading - self.pp_heading)))
        backward_dist = filtered_ranges[idx_minangles]
        look_dist = 0.22 if howparked == "backward_parking" else 0.28
        in_dist = 0.05
        goal_pos_x = xr - (backward_dist - look_dist) * cos(self.pp_heading) + in_dist * sin(self.pp_heading)
        goal_pos_y = yr - (backward_dist - look_dist) * sin(self.pp_heading) - in_dist * cos(self.pp_heading)
        self.path = adjustable_path_points("linear", (xr, yr), goal=(goal_pos_x, goal_pos_y))
        print("I am here 3")
        self.change_to_reversed()
        print("i am stucked")
        self.__pure_pursuit()
        print("I am here 4")
        rospy.sleep(1.0)

        if howparked == "forward_parking":
            self.path = adjustable_path_points("parking_out",(goal_pos_x, goal_pos_y), heading=self.pp_heading + pi)
            self.ld = 0.32

        if howparked == "backward_parking":
           
            print(self.pp_heading)
            self.path = adjustable_path_points("parking",(goal_pos_x, goal_pos_y), heading=self.pp_heading + pi)
            self.ld = 0.32

        self.change_to_forward()
        self.__pure_pursuit()
```