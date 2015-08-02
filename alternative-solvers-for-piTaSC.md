## Extend piTaSC with inequality constraints
To set inequality constraints for a robot task the system of linear equations (y=A*dq) is defined as a callable python function which has to be minimized. To solve the system of linear equations a numerical method is used, which finds the best possible solution for the problem. The inequality constraints are side conditions for the system of linear equations and will be considered by the numerical method.

## Switching tasks to avoid obstacles

## fill