Welcome to the El2425_Automatic_Control_Group1 wiki!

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
The X-axis Minimum and Maximum are defined -1 and 1.5 respectively. Similarly, for Y-axis Minimum and Maximum are defined -1.8 and 1.5. This defines the Rectangle,25 points are generated in each axis and passed on to pure-pursit algorithm to move the vehicle in this rectangle.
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


Subscribing to ROS-SEVA1/odom, odometry gives us initial vehicle pose controller
The iteration is run while the self-path points are not empty or it hasn't reached the goal.
the heading is the initial angular pose.L is length between front and rear tyre=0.32,ld is the distnce between intial pose from mocap and intial self goal,Des_heading  gives us the desied angle to move in curve,phi is the difference between des_heading and current heading which gives us the curve 2sin(phi)/ld,desired phi now becomes arctan(L¤curve)
_logic:if des is more then 45_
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
The Vehicle should stop immediately if it encounters an obstacle in front of it. (1 meter ahead of vehicle nose is the threshold, the field of vision range is (pi-pi/6).
## Lidar
The lidar gives us min and max angle of vision, correspondingly to each index the max value of the range is 12m, if the response is more then 12m. It gives us inf.Code login checks the EStop variable to be zero if lidar is ON, Once its on and encounters range to be less then threshold. Speed is updated to -10. Once it is removed speed takes back to the course of the original speed.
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
## Allinging the vehicle in parellel to parking vehicle.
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
## changing lane
## Parallel parking 
## Reverse parking

## coming out of parking space and joining the path