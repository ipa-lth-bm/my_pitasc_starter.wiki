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
1) keep all joint 1 between limit_min and limit_max:  
`b1 = lambda x: np.array( (scene.measurements['joint_1'] + x[0]) - scene.links[0].limit_min )`  
`b2 = lambda x: np.array( scene.links[0].limit_max - (scene.measurements['joint_1'] + x[0]) )`  
2) keep end effector z value between 0.1 and 0.5:  
`b3 = lambda x: direct_kinematic(x)[2] - 0.1`
`b4 = lambda x: 0.5 - direct_kinematic(x)[2]`

## Switching tasks to avoid obstacles

## fill