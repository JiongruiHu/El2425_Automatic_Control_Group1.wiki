Welcome to the El2425_Automatic_Control_Group1 wiki!
The given logic diagram gives and over view of the system,each block has been described in the document for more insights.
![Logic flow diagram](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/automatic%20control%20(2).jpg)
The location of the vehicle is detected by the motion cameras placed inside the lab and are pulled by subscribing to the pose-"SVEA1/odom", Odometry.
### Interfacing the vehicle to lab environment
commands to run before running the controller.Connect to SML lab server-_ssh nvidia@11.0.1.5__Password: Nevada
Connect to your vehicle getting mocap data via: roslaunch low_level_interface SVEA1.launch

# Path point generation function
The aim is to follow a particle predefined path which is made generation and combination of points. 

(Path_points.py does this task).The Arena is 4x4m hence we have taken 36 points

* 1.'circle' returns x,y value in circle with radius 1m, from the origin.
* 2.'Linear'takes initial (x0,y0 )(-1,1) and final point x,y(1,1) the distance b/w these points is our path.
* 3.'Ellipse'the major is 1m and minor axis is 0.5m, gives points in line space from -pi to pi.
* 4.Rectangle-which is used as a default case.
## Generating points on a rectangle path
The X-axis Minimum and Maximum are defined -1 and 1.5 respectively. Similarly, for Y-axis Minimum and Maximum are defined -1.8 and 1.5. This defines the Rectangle,25 points are generated in each axis and passed on to pure-pursuit algorithm to move the vehicle in this rectangle.
### Finding the closest point in Rectangular path from the current location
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
Also ,the vehicle should stop immediately if it detects an obstacle.
### E-Stop Functionality
The vehicle should stop immediately if it encounters an obstacle in front of it. (1 meter ahead of vehicle nose is the threshold, the field of vision range is (pi-pi/6).
#### Lidar
The lidar gives us min and max angle of vision, correspondingly to each index the max value of the range is 12m, if the response is more then 12m. It gives us inf. Code login checks the EStop variable to be zero if lidar is ON, Once its on and encounters range to be less then threshold. Speed is updated to -10. Once it is removed speed takes back to the course of the original speed.
The code is incorporated with pure pursuit path planning with speed controller.

## PurePursit Tracking
This section is used to move the vehicle to a given points-which are input to this function. 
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
The steer is published out on ROS which updates the angle and speed of the vehicle making it reach goal points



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
Upon detection of an obstacle to the right of the car, the car will scan and attempt to find the corners of the obstacles forming a gap.
![parking gap lidar](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/lidar%20(1).jpg)



Since the results of the lidar scans take the form of a series of angles with corresponding distance to the nearest obstacle in that direction, finding the corner of the closer vehicle is a simple matter of determining the first angle, after the 90 degree angle to the right of the car, where the distance makes a positive jump discontinuity. The corresponding angle and distance, along with the SVEA vehicle’s current position and heading, uniquely determines the position of the first corner.

Finding the position of the second corner is more difficult. The logic goes as follows: The second angle of the second corner is the last scan point counting from the right and forwards, facing to the right and closer than some threshold distance from the SVEA vehicle, where the distance is smaller than the previous scan point. However, since the second corner is much further away than the first, the gap between two scan points is in general much larger. Thus, the accuracy of the positioning is lower than for the first corner. Thus this position is only used for an initial estimate - when necessary, the second corner is more accurately determined, see “Parking lot measurement”.

The scanning continues until both corners have been found.
![Parking Gap](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/48383157_329143521270301_7044843059569229824_n.jpg)

CODE: PREEMPTIVE CORNER FINDING (if any)
```
def preemptive_corner_finding(self, ranges, angles):
        i = 0
        filtered_ranges = []
        filtered_angles = []
        for i in range(len(ranges)):
            if ranges[i] < 12:  # Filters away "infinity noise"
                filtered_ranges.append(ranges[i])
                filtered_angles.append(angles[i])
        tmpAngles, tmpRanges = [], []
        for i in range(len(filtered_angles)):
            if (0<= angles[i] < pi):    # Only looks in the right demicircle (left of lidar)
                tmpAngles.append(filtered_angles[i])
                tmpRanges.append(filtered_ranges[i])
        # Next, we only look at the values that are in front of the angle with the closest range.
        newAngles = tmpAngles[argmin(tmpRanges):]  # newAngles is from the angles where the shortest range starts
        newRanges = tmpRanges[argmin(tmpRanges):]  # newRanges is from the shortest range
        DeltaRanges = [j - i for i, j in zip(newRanges[:-1], newRanges[1:])]  # first derivative of ranges
        first_corner_x, first_corner_y = None, None
        second_corner_x, second_corner_y = None, None
        for i in range(len(DeltaRanges)):
            # If there is a positive jump discontinuity in distance after the closest value, we found the first corner
            if DeltaRanges[i] > 0.15:   
                first_corner_idx = i
                l1 = newRanges[first_corner_idx]
                # Local coordinates of vehicle in behind
                first_corner_x = -l1 * cos(newAngles[first_corner_idx])
                first_corner_y = -l1 * sin(newAngles[first_corner_idx])
                # If we find the first corner, we start looking for the second
                if first_corner_x and not self.found_path:
                    xr, yr, heading = self.__find_current_position()
                    first_corner_x_real = xr + first_corner_x * cos(heading) - first_corner_y * sin(heading)
                    first_corner_y_real = yr + first_corner_x * sin(heading) + first_corner_y * cos(heading)
                    close_point_x = -newRanges[0] * cos(newAngles[0])
                    close_point_y = -newRanges[0] * sin(newAngles[0])
                    close_point_x_real = xr + close_point_x * cos(heading) - close_point_y * sin(heading)
                    close_point_y_real = yr + close_point_x * sin(heading) + close_point_y * cos(heading)
                    vehicle_heading = arctan2(first_corner_y_real - close_point_y_real,
                                              first_corner_x_real - close_point_x_real)
                    path_length = 2
                    outward_distance = 0.3
                    start_point_x = close_point_x_real - outward_distance * sin(vehicle_heading)
                    start_point_y = close_point_y_real + outward_distance * cos(vehicle_heading)
                    goal_point_x = start_point_x + path_length * cos(heading)
                    goal_point_y = start_point_y + path_length * sin(heading)
                    #self.path = adjustable_path_points("linear", (start_point_x, start_point_y),
                    #                                   (goal_point_x, goal_point_y))
                    self.found_path = True
                DeltaRanges.reverse()       # Look for the last point, closer than l2 meters, where the distances increase
                for j in range(len(DeltaRanges)):
                    if DeltaRanges[j] < -0.01:
                        second_corner_idx = len(DeltaRanges) - 1 - j
                        l2 = newRanges[second_corner_idx]
                        if l2 < 2.0:
                            test_corner_y = -l2 * sin(newAngles[second_corner_idx])
                            if abs(test_corner_y - first_corner_y) <= 0.1:
                                #print("Angle: ",newAngles[second_corner_idx])
                                #print("Range: ",newRanges[second_corner_idx])
                                #print("MinAngle: ",newAngles[0])
                                #print("MinRange: ",newRanges[0])
                                second_corner_x = -l2 * cos(newAngles[second_corner_idx])
                                second_corner_y = -l2 * sin(newAngles[second_corner_idx])
                                break
                break

        # Calculate the distance between the 1st corner and 2nd corner
        if second_corner_x:
            self.parking_lot_dist = dist((first_corner_x, first_corner_y), (second_corner_x, second_corner_y))
        else:
            return
        if 0.7 <= self.parking_lot_dist < 1.1:      # Prepare for parallel parking using parking_stop
            self.has_parking_spot = True
            self.current_start_distance = -second_corner_y       
            self.parking_identified = 0     
            print("Preparing parallel parking, the distance <1.1")
            xr, yr, heading = self.__find_current_position()
            second_corner_x_real = xr + second_corner_x * cos(heading) - second_corner_y * sin(heading)
            second_corner_y_real = yr + second_corner_x * sin(heading) + second_corner_y * cos(heading)
            self.pp_corner = (second_corner_x_real, second_corner_y_real)
            print("Second corner :", (second_corner_x_real, second_corner_y_real))

        elif self.parking_lot_dist >= 1.1: # Prepare for forwardparking
            # self.has_parking_spot = True
            self.parking_identified = 3     # find large parking spot
            xr, yr, heading = self.__find_current_position()
            first_corner_x_real = xr + first_corner_x * cos(heading) - first_corner_y * sin(heading)
            first_corner_y_real = yr + first_corner_x * sin(heading) + first_corner_y * cos(heading)
            second_corner_x_real = xr + second_corner_x * cos(heading) - second_corner_y * sin(heading)
            second_corner_y_real = yr + second_corner_x * sin(heading) + second_corner_y * cos(heading)
            self.fp_corner = (first_corner_x_real, first_corner_y_real)
            print("Preparing forward parking,dist > 1.1")
            print("First corner local: ",(first_corner_x, first_corner_y))
            print("First corner :", self.fp_corner)
            print("Distances :", self.parking_lot_dist)
            print("Second corner :", (second_corner_x_real, second_corner_y_real))
            self.ld = 0.32
            self.doing_forward_parking = True
            self.forward_parking()
            # just drive in directly
```
## Forward parking


Using the estimated positions of the two corners, it is possible to estimate the length of the parking lot. If this is greater than some threshold distance, parallel parking is unnecessary, and the vehicle thereby initiates forward parking.

In forward parking mode, the vehicle calculates an arctangens path based on the first corner and its own current heading, see below picture.

![forward parking](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/forwardpark.jpg)

![forward parking](https://github.com/JiongruiHu/El2425_Automatic_Control_Group1/blob/master/48266716_272348343429046_3524006510155792384_n.png)

It then follows said path as described in “Path following functionality”, upon which it stops.

```
    ## Creates an arctan path which it lets the pure pursuit algorithm follow until it ends, based on the calculated corners.
    def forward_parking(self):
        outward_distance = 0.3
        parallel_distance = -0.4
        heading = arctan2(self.path[1][1] - self.path[0][1], self.path[1][0] - self.path[0][0])
        start_x = parallel_distance * cos(heading) - outward_distance * sin(heading) + self.fp_corner[0]
        start_y = parallel_distance * sin(heading) + outward_distance * cos(heading) + self.fp_corner[1]
        print("Start position: ", (start_x, start_y))
        self.path = adjustable_path_points("parking_forward", (start_x, start_y), heading=heading)
        self.has_parking_spot = False
        self.pp_heading = heading
        self.parked = True
```
## Parking lot measurement
If the lot is estimated to be shorted than the above threshold distance, the vehicle will not attempt forward parking. Instead, it will drive along its linear path until it is side by side with
the vehicle in front. It will then immediately scan to its right, which will provide a more accurate measurement of the position of the second corner.

Using this corner, the program will re-calculate the length of the parking lot. If it is found to be longer than another (shorter) threshold distance, the car will realign in order to prepare for parallel parking.

```
def parking_stop(self, data):
        angles = arange(data.angle_min, data.angle_max + data.angle_increment, data.angle_increment)
        ranges = data.ranges
        parking_threshold = 0.7
        pp_len_threshold = 0.7  # Length of gap, subject to change
        for i in range(len(angles)):
            if (angles[i] < pi / 2 + pi / 50) and (angles[i] > pi / 2 - pi / 50):
                if self.parking_identified == -1:       # Finding corners preemptively
                    self.preemptive_corner_finding(ranges, angles)
                elif self.parking_identified == 0:            # No lot identified yet
                    if ranges[i] < parking_threshold:
                        return
                    elif angles[i+1] > pi / 2 + pi / 50 or angles[i+1] < pi / 2 - pi / 50:    # All relevant angles passed test
                        # Identified start of lot
                        self.parking_lot_start = [self.car_pose.pose.pose.position.x, self.car_pose.pose.pose.position.y]
                        self.parking_identified = 1
                        # Change lane to be sufficiently close to parked vehicles
                        path_heading = arctan2(self.path[1][1] - self.path[0][1], self.path[1][0] - self.path[0][0])
                        xr,yr,_ = self.__find_current_position()
                        gamma = arctan2(self.pp_corner[1]-yr, self.pp_corner[0]-xr)
                        dl = dist((xr,yr),self.pp_corner)
                        self.current_start_distance = dl*sin(path_heading-gamma)
                        outward_distance_to_move = 0.3 - self.current_start_distance    # Lane adjustment
                        self.change_lane(parallell_distance=2.0, outward_distance=outward_distance_to_move)
                elif ranges[i] < parking_threshold and self.parking_identified == 1:    # Start but not end of lot identified
                    parking_lot_end = [self.car_pose.pose.pose.position.x, self.car_pose.pose.pose.position.y]
                    self.parking_lot_dist = dist(parking_lot_end, self.parking_lot_start)   # Checks that the lot is long enough
                    if self.parking_lot_dist > pp_len_threshold:
                        self.has_parking_spot = True
                    if self.has_parking_spot:
                        self.parking_identified = 2             # parking_stop will detect no more lots
                        self.generate_obs_list(angles, ranges)
                        self.pp_range = ranges[i]
                        self.pp_angle = angles[i]
                        self.__set_pp_corner(data)
                        self.parallell_parking_start()
                    elif self.parking_lot_dist > 0.03:          # Fix for slanted walls of obstacles.
                        self.parking_identified = 0
                    else:
                        self.tried = True
```


## Realignment
Upon finding the parking lot too short to forward park, the vehicle will use the estimated position of the second corner to change its lane - that is, following a linear path that is parallel to its currently followed path but which keeps itself a certain outward distance away from the longer side of the vehicle in front.

```
 ## Changes a linear path to another parallel one, a certain outward_distance away, with a length of parallel distance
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
Upon measuring the second corner as described above, the vehicle will reposition itself by following a linear path to a certain point in relation to the second corner.
```
## Finds the preferred position and start point of backwards path based on a recently measured corner, and goes there.
    def parallell_parking_start(self):
        #Car positioning
        self.pp_heading = self.current_heading
        parallell_distance = 0.5        # Distance in the car's direction between corner and starting point
        outward_distance = 0.3      # Same, but to the left
        xg = self.pp_corner[0] + (parallell_distance * cos(self.current_heading)) - (outward_distance*sin(self.current_heading))
        yg = self.pp_corner[1] + (parallell_distance * sin(self.current_heading)) + (outward_distance*cos(self.current_heading))
        xr, yr, __ = self.__find_current_position()
        start_path = adjustable_path_points("linear", (xg, yg), (xg, yg))
        self.path = start_path      # Causes the pure pursuit algorithm to readjust to the new path
        #Arctan start point
        Atan_parallell_distance = 0.29        # Distance in the car's direction between corner and starting point
        Atan_outward_distance = 0.4      # Same, but to the left
        Atan_x = self.pp_corner[0] + (Atan_parallell_distance * cos(self.current_heading)) - (Atan_outward_distance*sin(self.current_heading))
        Atan_y = self.pp_corner[1] + (Atan_parallell_distance * sin(self.current_heading)) + (Atan_outward_distance*cos(self.current_heading))
        self.Atan_start = [Atan_x, Atan_y]
        self.preparing_to_park = True
```
## Parallel parking
Upon repositioning itself, the vehicle will calculate an arctangens curve based on the position of the second corner and the heading of the vehicle in front. Next, it will follow this trajectory in reverse. If it reaches the end of this path, or if it fulfills all of the following conditions:

* The vehicle is sufficiently far away from the car in front
* The vehicle is sufficiently far to the right
* The vehicle is sufficiently well aligned to the currently parked obstacles

the vehicle will stop. After this, it will reposition itself by going forwards to a point slightly behind the obstacle in front.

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
Whether the vehicle performed forward parking or parallel parking, the vehicle may leave the parking lot. In fact, in the current version of the code, it will begin to do so after a few seconds. In this endeavor, the vehicle first determines the distance to the obstacle behind it using the lidar. After this, it drives, in reverse, as far back as this  measurement allows without crashing. Finally, it follows an arctangens path forwards out of the parking lot, which finishes the parking process. It will then drive along the rectangle for a while before attempting to detect a new parking lot.

```
 ## Looks behind the vehicle, goes as far back as it can, and follow an arctan path out of the parking lot
    def leave_from_parking(self, howparked):
        # Preprocess the scan data, remove infinity noise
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
        look_dist = 0.22 if howparked == "backward_parking" else 0.28       # Heuristic
        in_dist = 0.05
        goal_pos_x = xr - (backward_dist - look_dist) * cos(self.pp_heading) + in_dist * sin(self.pp_heading)
        goal_pos_y = yr - (backward_dist - look_dist) * sin(self.pp_heading) - in_dist * cos(self.pp_heading)
        self.path = adjustable_path_points("linear", (xr, yr), goal=(goal_pos_x, goal_pos_y))
        self.change_to_reversed()
        self.__pure_pursuit()
        rospy.sleep(1.0)

        if howparked == "forward_parking":
            self.path = adjustable_path_points("parking_out",(goal_pos_x, goal_pos_y), heading=self.pp_heading + pi)
            self.ld = 0.32

        if howparked == "backward_parking":
            print("i am here 5")
            print(self.pp_heading)
            self.path = adjustable_path_points("parking",(goal_pos_x, goal_pos_y), heading=self.pp_heading + pi)
            self.ld = 0.32

        self.change_to_forward()
        self.__pure_pursuit()
```