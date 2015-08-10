## Extend piTaSC with inequality constraints
To set inequality constraints for a robot task the system of linear equations `y=A*dq` is defined as a callable python function which has to be minimized. To solve the system of linear equations a numerical method is used, which finds the best possible solution for the problem. The inequality constraints are side conditions for the system of linear equations and will be considered by the numerical method. Here the numerical method "Sequential Least SQuares Programming" (fmin_slsqp) from the python extension SciPy is used.

The inequalities for fmin_slsqp have the parameter name `ieqcons` and the datatype is `list`. It has to be a list of callable functions, such that `ieqcons[0..n](x,*args) >= 0.0` in a successfully optimized problem. The inequalities have to be computed as a function of the optimization vector x. In our case the `x` vector are the `delta_q`.

* define inequalities for joint values (joint space):  
For example:  
`actual_joint_value + delta_joint_value                   > joint_limit_min`  
`actual_joint_value + delta_joint_value - joint_limit_min > 0`
* define inequalities in cartesian space  
build direct kinematic from the used robot in dependency of dq

* Usage examples:  
1) keep joint 1 between limit_min and limit_max:  
`b1 = lambda x: np.array( (scene.measurements['joint_1'] + x[0]) - scene.links[0].limit_min )`  
`b2 = lambda x: np.array( scene.links[0].limit_max - (scene.measurements['joint_1'] + x[0]) )`  
2) keep end effector z value between 0.1 and 0.5:  
`b3 = lambda x: direct_kinematic(x)[2] - 0.1`
`b4 = lambda x: 0.5 - direct_kinematic(x)[2]`  
3) hold distance to an obstacle:  
`def b3(x):`  
`ee_x, ee_y, ee_z = direct_kinematic(x)`  
`distance_x = obstacle_x - ee_x`  
`distance_y = obstacle_y - ee_y`  
`distance_z = obstacle_z - ee_z`  
`distance_norm = sqrt(distance_x**2+distance_y**2+distance_z**2)`  
`scene.distance_to_obstacle = distance_norm`  
`return distance_norm - 0.1`  

* Necessary auxiliary function `direct_kinematic`  
Direct kinematic from base to end effector in dependency from current dq. x correspond to dq. This function has to be created for the used robot including the mounted tool. Example for Kuka LBR4:  
`def direct_kinematic(x):`   
`T1 = np.dot(scene.links[0].transform_offset,kin.TransformRotZ(scene.measurements['joint_1']+2.8407+ x[0]))`  
`T2 = np.dot(scene.links[1].transform_offset,kin.TransformRotZ(scene.measurements['joint_2']+ x[1]))`  
`T3 = np.dot(scene.links[2].transform_offset,kin.TransformRotZ(scene.measurements['joint_3']+ x[2]))`  
`T4 = np.dot(scene.links[3].transform_offset,kin.TransformRotZ(scene.measurements['joint_4']+ x[3]))`  
`T5 = np.dot(scene.links[4].transform_offset,kin.TransformRotZ(scene.measurements['joint_5']+ x[4]))`  
`T6 = np.dot(scene.links[5].transform_offset,kin.TransformRotZ(scene.measurements['joint_6']+ x[5]))`  
`T7 = np.dot(scene.links[6].transform_offset,kin.TransformRotZ(scene.measurements['joint_7']+ x[6]))`  
`T8 = scene.links[7].transform`  
`T9 = kin.TransformRPY(0,0,0.106,0,0,0) #transform for gripper simple_pole`  
`T = T1.dot(T2).dot(T3).dot(T4).dot(T5).dot(T6).dot(T7).dot(T8).dot(T9)`  
`## return x,y,z of end effector`  
`return T[0,3],T[1,3],T[2,3]`  

* Add and remove inequalities from the `ieqcons` list:  
`solver.add_inequality([b1,b2,b3,...])`  
`solver.remove_inequality([b1,b2,b3,...])`  

***

* **Line of action for usage**:
    1. Things to do in your `start_up_script.py`:
        - Define a dedicated callable function for each desired inequality. Either as a lambda function or a "full" python function. Make sure that there is a return value, like mentioned above.
        - Define a auxiliary function for the used robots direct kinematic, if you need it.
        - Create an object from class `Solver_FMIN_SLSQP`.
        - Add desired inequalities to the solver.
    2. Run your start script.
    3. _Optional_: If you are familiar with numerical optimization you can tune the solver parameters in the file `solver_fmin_slsqp.py`. You can find a complete list of parameters in the SciPy Documentation: http://docs.scipy.org/doc/scipy-0.15.0/reference/generated/scipy.optimize.fmin_slsqp.html

***

## Switching tasks to avoid obstacles
Will be added soon!
